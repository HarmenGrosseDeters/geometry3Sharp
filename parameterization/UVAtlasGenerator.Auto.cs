// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;

namespace g3
{
    public partial class UVAtlasGenerator
    {
        // Step 2: flat-face tolerances (dihedral <= 0.1 deg, <= 1 deg from mean normal, > 0.1 % of surface area).
        static readonly double AutoFlatDihedralCos = Math.Cos(0.1 * MathUtil.Deg2Rad);
        static readonly double AutoFlatPlaneCos = Math.Cos(1.0 * MathUtil.Deg2Rad);
        const double AutoFlatMinAreaShare = 0.001;
        const double AutoRigidFlatMinAreaShare = 0.01;
        const double AutoRigidSharpOutlineShare = 0.5;
        static readonly double AutoHiddenSeamCos = Math.Cos(30.0 * MathUtil.Deg2Rad);

        // Step 5: glue rules and refusal thresholds.
        const double AutoMinSharedBorderRel = 1e-6;
        const double AutoRigidWeldTolScale = 0.1 / 1024.0;
        const double AutoRefitMaxConformal = 1.05;
        const double AutoRefitMaxArea = 0.1;
        const double AutoRefitMaxStretch = 1.5;
        const double AutoRefitStretchQuantile = 0.99;
        const double AutoRefitCutAllowance = 0.99;
        const double AutoRefitRigidStretchLimit = 1.02;
        const double AutoRefitRigidBentAreaShare = 0.02;
        const double AutoGlueMaxLongSide = 1.0;
        const double AutoGlueLongSideGrowth = 1.1;
        const double AutoGlueBoxAreaGrowthFactor = 0.2;
        static readonly double AutoRound2VisibleCos = Math.Cos(75.0 * MathUtil.Deg2Rad);
        const double AutoRound2BoxAreaGrowthFactor = 0.05;
        const double AutoEarlyOutlineAreaFactor = 1.5;
        const double AutoEarlyOutlineLongFactor = 1.2;

        // Second start (cone growth) rules.
        const double AutoSecondStartConeAngleDeg = 20.0;
        const double AutoSecondStartRoundnessWeight = 0.1;
        const double AutoSecondStartMinGain = 0.03;
        const double AutoSeamScoreHiddenWeight = 0.2;

        // Step 6: holdback cut rules.
        const int AutoMaxCuts = 16;
        const int AutoMaxUnkeptCuts = 8;
        const int AutoMaxUnkeptCutsMany = 3;
        const int AutoManyChartsThreshold = 500;
        const double AutoCutLongSideMin = 1.0;
        const double AutoCutWasteMin = 0.05;
        const double AutoCutKeepStepGain = 0.10;
        const double AutoCutKeepTotalRatio = 1.25;
        const double AutoCutHiddenCapacityFactor = 0.2;
        static readonly double[] AutoCutBands = { 0.35, 0.40, 0.47 };

        // Step 7: rounding-defect peel passes.
        const int AutoMaxPeelPasses = 6;
        // CubeWithCaps(4) needs 1.12, web 1585 reaches 1.56.
        internal const double AutoPeelMaxOutlineRatio = 1.25;
        internal int AutoPeelExtraChartBudget = 4096;

        // Rule 1: drawn-out sliver limit in evaluate() (Methods.Auto only).
        internal const double AutoMaxEdgeLengthRatio = 2.0;

        // Rule 2: joining work limits per start across both rounds (in triangle-units; tracked in exact tenths).
        internal long AutoGlueRefitWorkLimit = 3_000_000;
        internal long AutoGlueMaxWorkLimit = 6_000_000;

        // Rule 3: stop losing second start once its work exceeds both thresholds and its seam score is not lower.
        internal long AutoStopStart2MinWork = 1_500_000;
        internal double AutoStopStart2WorkRatio = 1.5;

        // Diagnostic counters and internal test switches (counters reset on every Compute() call).
        internal int AutoRefitAttempts;
        internal int AutoCutsApplied;
        internal int AutoPeelPasses;
        internal int AutoFallbackUsed;
        internal int AutoGlueRefusedMean;
        internal int AutoGlueRefusedMaxStretch;
        internal int AutoGlueRefusedCut;
        internal int AutoGlueRefusedBent;
        internal int AutoGlueRefusedLongSide;
        internal int AutoGlueRefusedBoxArea;
        internal int AutoGlueRefusedCache;
        internal int AutoEarlyOutlineRefused;
        internal bool AutoSecondStartKept;
        internal bool AutoFallbackEarlyAborted;
        internal double AutoGlueWork;
        internal double AutoStart1GlueWork;
        internal double AutoStart2GlueWork;
        internal bool AutoStart2Rule3Checked;
        internal bool AutoStart2StoppedEarly;
        internal bool AutoGlueRefitLimitHit;
        internal bool AutoGlueMaxLimitHit;
        long autoGlueWorkTenths;

        internal bool AutoDisableEarlyOutlineRefusal;
        internal bool AutoDisableFallbackEarlyAbort;
        internal bool AutoDisableEdgeStretchLimit;
        internal bool AutoDisableGlueWorkLimit;
        internal bool AutoDisableStopLosingStart;
        internal Action<Func<bool>> AutoStart1Hook;
        internal bool AutoSerialStarts;
        internal bool AutoSerialGlue;
        internal bool AutoSerialCut;

        // Per-work-triangle original input vertex ids and whether any joined work vertex combines distinct input ids.
        Index3i[] workTriInputV;
        bool workHasSplitInputVertices;

        double[] autoArea;
        Vector3d[] autoNormal;
        bool[] autoRigid;
        double autoTotalArea;

        sealed class AutoFlatRegion
        {
            public List<int> Tris;
            public double Area;
        }

        // Shared progress/completion barrier between start 1 and start 2 for Rule 3.
        // Start 1 always runs on the caller thread and signals Done in both success and catch paths so start 2 can never deadlock.
        sealed class AutoStart1Sync : IDisposable
        {
            public readonly System.Threading.ManualResetEventSlim Done = new System.Threading.ManualResetEventSlim(false);
            long liveWorkTenths;
            int waitingStart2;
            public bool Succeeded { get; private set; }
            public long FinalWorkTenths { get; private set; }
            public double FinalScore { get; private set; }

            public bool IsDone { get { return Done.IsSet; } }
            public bool IsStart2Waiting { get { return System.Threading.Volatile.Read(ref waitingStart2) != 0; } }

            public void UpdateLiveWorkTenths(long workTenths)
            {
                System.Threading.Volatile.Write(ref liveWorkTenths, workTenths);
            }

            public long ReadLiveWorkTenths()
            {
                return System.Threading.Volatile.Read(ref liveWorkTenths);
            }

            public void CompleteSuccess(long workTenths, double score)
            {
                System.Threading.Volatile.Write(ref liveWorkTenths, workTenths);
                FinalWorkTenths = workTenths;
                FinalScore = score;
                Succeeded = true;
                Done.Set();
            }

            public void CompleteFailed()
            {
                Succeeded = false;
                Done.Set();
            }

            public void WaitForStart1()
            {
                if (Done.IsSet) return;
                System.Threading.Volatile.Write(ref waitingStart2, 1);
                try {
                    Done.Wait();
                } finally {
                    System.Threading.Volatile.Write(ref waitingStart2, 0);
                }
            }

            public void Dispose()
            {
                Done.Dispose();
            }
        }

        // Exact-position key normalizing -0.0 to +0.0.
        struct ExactPosKey : IEquatable<ExactPosKey>
        {
            public readonly double X, Y, Z;
            public ExactPosKey(Vector3d p)
            {
                X = p.x + 0.0;
                Y = p.y + 0.0;
                Z = p.z + 0.0;
            }
            public bool Equals(ExactPosKey o) { return X == o.X && Y == o.Y && Z == o.Z; }
            public override bool Equals(object o) { return o is ExactPosKey && Equals((ExactPosKey)o); }
            public override int GetHashCode()
            {
                unchecked {
                    int h = X.GetHashCode();
                    h = (h * 397) ^ Y.GetHashCode();
                    h = (h * 397) ^ Z.GetHashCode();
                    return h;
                }
            }
        }

        void resetAutoDiagnostics()
        {
            AutoRefitAttempts = 0;
            AutoCutsApplied = 0;
            AutoPeelPasses = 0;
            AutoFallbackUsed = 0;
            AutoGlueRefusedMean = 0;
            AutoGlueRefusedMaxStretch = 0;
            AutoGlueRefusedCut = 0;
            AutoGlueRefusedBent = 0;
            AutoGlueRefusedLongSide = 0;
            AutoGlueRefusedBoxArea = 0;
            AutoGlueRefusedCache = 0;
            AutoEarlyOutlineRefused = 0;
            AutoSecondStartKept = false;
            AutoFallbackEarlyAborted = false;
            AutoGlueWork = 0;
            AutoStart1GlueWork = 0;
            AutoStart2GlueWork = 0;
            AutoStart2Rule3Checked = false;
            AutoStart2StoppedEarly = false;
            AutoGlueRefitLimitHit = false;
            AutoGlueMaxLimitHit = false;
            autoGlueWorkTenths = 0;
            workTriInputV = null;
            workHasSplitInputVertices = false;
            autoArea = null;
            autoNormal = null;
            autoRigid = null;
            autoTotalArea = 0;
        }

        bool computeAuto()
        {
            resetAutoDiagnostics();
            Status = UVAtlasStatus.Success; Error = null; AtlasMesh = null; UV = null;
            ChartLimit = MaxCharts == DefaultMaxCharts ? 4 * DefaultMaxCharts : MaxCharts;
            limitStopped = false;
            UsedOutlinePacking = false;
            globalUnfoldSteps = 0;
            ChartCount = ChartsOverLimit = ConeCount = ConeComponents = ComponentCount = InconsistentWindingEdges = CollapsedTriangleCount = ZeroAreaInputTriangles = FloatRoundingDefects = UnfoldedChartCount = RepairPasses = 0;
            SlimSkipped = DistanceSplits = 0; SeamLength = 0; Coverage = 0; AchievedPadding = 0; PaddingLowered = false;
            Charts = new List<ChartInfo>(); ConeAttempts = new List<ConeAttempt>();
            Overlap = null; Distortion = null; StoredOverlap = null;
            AtlasToInputVertex = AtlasToInputTriangle = TriangleChart = null;
            if (Pack && !(Padding >= 0 && Padding < UVPacker.MaxPadding))
                return fail(UVAtlasStatus.InvalidInput, "Padding must be in [0, " + UVPacker.MaxPadding.ToString(System.Globalization.CultureInfo.InvariantCulture) + "), is " + Padding.ToString("R", System.Globalization.CultureInfo.InvariantCulture));
            if (Mesh.TriangleCount == 0)
                return fail(UVAtlasStatus.InvalidMesh, "mesh has no triangles");
            foreach (int vid in Mesh.VertexIndices()) {
                Vector3d p = Mesh.GetVertex(vid);
                if (!MathUtil.IsFinite(p.x) || !MathUtil.IsFinite(p.y) || !MathUtil.IsFinite(p.z))
                    return fail(UVAtlasStatus.InvalidMesh, "vertex " + vid + " has a non-finite coordinate");
            }

            // Same unit-scale normalization as compute() so thresholds act on unit edges and 2^k scales stay bit-identical.
            scaleExp = gs.IntrinsicTriangulation.EdgeExponent(Mesh);
            double maxCoord = 0;
            foreach (int vid in Mesh.VertexIndices()) {
                Vector3d p = Mesh.GetVertex(vid);
                maxCoord = Math.Max(maxCoord, Math.Max(Math.Abs(p.x), Math.Max(Math.Abs(p.y), Math.Abs(p.z))));
            }
            if (maxCoord > 0)
                scaleExp = Math.Max(scaleExp, MathUtil.FloorLog2(maxCoord) - 500);

            bool[] inconsistent = new bool[Mesh.MaxEdgeID];
            foreach (int eid in Mesh.EdgeIndices()) {
                if (MeshDiscCut.HasInconsistentWinding(Mesh, eid)) {
                    inconsistent[eid] = true;
                    InconsistentWindingEdges++;
                }
            }
            work = MeshDiscCut.SplitAlongEdges(Mesh, eid => inconsistent[eid], out workToV, out workToT);
            if (work == null)
                return fail(UVAtlasStatus.InvalidMesh, "could not split the bowtie vertices");
            if (scaleExp != 0) {
                foreach (int vid in work.VertexIndices()) {
                    Vector3d p = work.GetVertex(vid);
                    work.SetVertex(vid, new Vector3d(
                        ExactPoint3.ScaleB(p.x, -scaleExp),
                        ExactPoint3.ScaleB(p.y, -scaleExp),
                        ExactPoint3.ScaleB(p.z, -scaleExp)));
                }
            }

            // Step 1: join coincident corners for division (leaving Mesh unchanged).
            joinWorkForAuto();
            ComponentCount = triangleComponents(work).Count;

            double totalArea = 0;
            foreach (int tid in work.TriangleIndices())
                totalArea += work.GetTriArea(tid);
            autoTotalArea = totalArea;

            // Step 2: whole flat faces (holes allowed).
            List<AutoFlatRegion> flatRegions;
            precomputeAutoWorkGeometry(totalArea, out autoArea, out autoNormal, out flatRegions);
            var flatCharts = new List<Chart>();
            var isAtom = new bool[work.MaxTriangleID];
            for (int i = 0; i < flatRegions.Count; ++i) {
                List<int> tris = flatRegions[i].Tris;
                Chart c = isOnePlane(tris) ? projectPlanar(tris) : null;
                if (c == null) continue;
                flatCharts.Add(c);
                for (int k = 0; k < tris.Count; ++k)
                    isAtom[tris[k]] = true;
            }
            markRigidFlatFaces(flatRegions, totalArea);

            // Step 3, 4 & 5: curved rest + two-round gluing (with isolated second cone-growth start when rest is non-empty).
            int splitLimit = MaxCharts == DefaultMaxCharts ? 4 * DefaultMaxCharts : MaxCharts;
            ChartLimit = splitLimit;
            var rest = new List<int>();
            foreach (int tid in work.TriangleIndices())
                if (!isAtom[tid])
                    rest.Add(tid);
            List<List<int>> restParts = autoConnectedParts(rest);
            bool autoSplitsExceeded = false;
            if (restParts.Count == 0) {
                charts = glueAutoCharts(flatCharts, totalArea);
                AutoGlueWork = autoGlueWorkTenths / 10.0;
                AutoStart1GlueWork = AutoGlueWork;
            } else {
                UVAtlasGenerator start1 = cloneForAutoStart(flatCharts);
                UVAtlasGenerator start2 = cloneForAutoStart(flatCharts);
                bool ex1 = false, ex2 = false;
                using (var sync = new AutoStart1Sync()) {
                    if (!gParallel.SerialOnThisThread && !AutoSerialStarts && Environment.ProcessorCount > 1) {
                        System.Threading.Tasks.Task<bool> t2 = System.Threading.Tasks.Task.Run(() =>
                            start2.runAutoStart(restParts, true, splitLimit, totalArea, sync, isStart1: false));
                        Exception start1Ex = null;
                        try {
                            if (AutoStart1Hook != null)
                                AutoStart1Hook(() => sync.IsStart2Waiting);
                            ex1 = start1.runAutoStart(restParts, false, splitLimit, totalArea, sync, isStart1: true);
                            sync.CompleteSuccess(start1.autoGlueWorkTenths, autoSeamScore(start1.charts));
                        } catch (Exception ex) {
                            start1Ex = ex;
                            sync.CompleteFailed();
                        } finally {
                            if (start1Ex != null) {
                                try { t2.GetAwaiter().GetResult(); } catch { }
                            } else {
                                ex2 = t2.GetAwaiter().GetResult();
                            }
                        }
                        if (start1Ex != null)
                            System.Runtime.ExceptionServices.ExceptionDispatchInfo.Capture(start1Ex).Throw();
                    } else {
                        try {
                            if (AutoStart1Hook != null)
                                AutoStart1Hook(() => sync.IsStart2Waiting);
                            ex1 = start1.runAutoStart(restParts, false, splitLimit, totalArea, sync, isStart1: true);
                            sync.CompleteSuccess(start1.autoGlueWorkTenths, autoSeamScore(start1.charts));
                        } catch {
                            sync.CompleteFailed();
                            throw;
                        }
                        ex2 = start2.runAutoStart(restParts, true, splitLimit, totalArea, sync, isStart1: false);
                    }
                }

                bool keep2 = !start2.AutoStart2StoppedEarly
                    && start2.charts.Count > 0
                    && !(ex2 && !ex1)
                    && autoSeamScore(start2.charts) < autoSeamScore(start1.charts) * (1.0 - AutoSecondStartMinGain)
                    && autoOverArea(start2.charts) <= autoOverArea(start1.charts);
                UVAtlasGenerator winner = keep2 ? start2 : start1;
                autoSplitsExceeded = keep2 ? ex2 : ex1;
                AutoSecondStartKept = keep2;
                AutoStart1GlueWork = start1.autoGlueWorkTenths / 10.0;
                AutoStart2GlueWork = start2.autoGlueWorkTenths / 10.0;
                AutoStart2Rule3Checked = start2.AutoStart2Rule3Checked;
                AutoStart2StoppedEarly = start2.AutoStart2StoppedEarly;
                copyAutoStartWinner(winner);
            }

            // Step 6: cut holdback pieces (only when Pack is enabled).
            if (Pack) {
                int beforeCut = charts.Count;
                charts = cutHoldbackCharts(charts, totalArea);
                AutoCutsApplied = charts.Count - beforeCut;
            }

            // Steps 7, 8, 9: assemble with PR #4755 repair, no trySplitLongCharts, optional peel and 512-cell grid.
            int phaseBBudget = charts.Count + AutoPeelExtraChartBudget;
            assemble(allowLongSplit: false, autoMode: true, autoPhaseBBudget: phaseBBudget, autoSplitsExceeded: autoSplitsExceeded);

            // Step 1 tail: restore exact original input vertex ids where joined vertices differed.
            if (workHasSplitInputVertices && AtlasMesh != null && UV != null)
                splitJoinedAtlasVertices();

            // Step 10: never worse than today's Charts mode.
            if (Status != UVAtlasStatus.Success && Status != UVAtlasStatus.InvalidInput && Status != UVAtlasStatus.InvalidMesh) {
                bool autoValid = AtlasMesh != null && UV != null
                    && (Status == UVAtlasStatus.DistortionLimitExceeded || Status == UVAtlasStatus.ChartLimitExceeded);
                var fallback = (UVAtlasGenerator)MemberwiseClone();
                fallback.Method = Methods.Charts;
                fallback.abortAssembleIfOverLimit = autoValid && !AutoDisableFallbackEarlyAbort;
                fallback.AutoFallbackEarlyAborted = false;
                bool ok = fallback.Compute();
                AutoFallbackEarlyAborted = fallback.AutoFallbackEarlyAborted;
                if (ok) {
                    take(fallback);
                    AutoFallbackUsed = 1;
                    return true;
                }
                if (!autoValid && fallback.AtlasMesh != null && fallback.UV != null
                    && (fallback.Status == UVAtlasStatus.DistortionLimitExceeded || fallback.Status == UVAtlasStatus.ChartLimitExceeded)) {
                    take(fallback);
                    AutoFallbackUsed = 1;
                    return false;
                }
            }

            return Status == UVAtlasStatus.Success;
        }

        UVAtlasGenerator cloneForAutoStart(List<Chart> flatCharts)
        {
            var c = (UVAtlasGenerator)MemberwiseClone();
            c.charts = new List<Chart>(flatCharts);
            c.ConeAttempts = new List<ConeAttempt>();
            c.ConeCount = 0;
            c.ConeComponents = 0;
            c.SlimSkipped = 0;
            c.DistanceSplits = 0;
            c.globalUnfoldSteps = 0;
            c.Error = null;
            c.AutoRefitAttempts = 0;
            c.AutoGlueRefusedMean = 0;
            c.AutoGlueRefusedMaxStretch = 0;
            c.AutoGlueRefusedCut = 0;
            c.AutoGlueRefusedBent = 0;
            c.AutoGlueRefusedLongSide = 0;
            c.AutoGlueRefusedBoxArea = 0;
            c.AutoGlueRefusedCache = 0;
            c.AutoEarlyOutlineRefused = 0;
            c.AutoSecondStartKept = false;
            c.AutoGlueWork = 0;
            c.AutoStart1GlueWork = 0;
            c.AutoStart2GlueWork = 0;
            c.AutoStart2Rule3Checked = false;
            c.AutoStart2StoppedEarly = false;
            c.AutoGlueRefitLimitHit = false;
            c.AutoGlueMaxLimitHit = false;
            c.autoGlueWorkTenths = 0;
            return c;
        }

        void copyAutoStartWinner(UVAtlasGenerator w)
        {
            charts = w.charts;
            ConeAttempts = w.ConeAttempts;
            ConeComponents = w.ConeComponents;
            ConeCount = w.ConeCount;
            SlimSkipped = w.SlimSkipped;
            DistanceSplits = w.DistanceSplits;
            globalUnfoldSteps = w.globalUnfoldSteps;
            Error = w.Error;
            AutoRefitAttempts = w.AutoRefitAttempts;
            AutoGlueRefusedMean = w.AutoGlueRefusedMean;
            AutoGlueRefusedMaxStretch = w.AutoGlueRefusedMaxStretch;
            AutoGlueRefusedCut = w.AutoGlueRefusedCut;
            AutoGlueRefusedBent = w.AutoGlueRefusedBent;
            AutoGlueRefusedLongSide = w.AutoGlueRefusedLongSide;
            AutoGlueRefusedBoxArea = w.AutoGlueRefusedBoxArea;
            AutoGlueRefusedCache = w.AutoGlueRefusedCache;
            AutoEarlyOutlineRefused = w.AutoEarlyOutlineRefused;
            autoGlueWorkTenths = w.autoGlueWorkTenths;
            AutoGlueWork = w.autoGlueWorkTenths / 10.0;
            AutoGlueRefitLimitHit = w.AutoGlueRefitLimitHit;
            AutoGlueMaxLimitHit = w.AutoGlueMaxLimitHit;
        }

        bool runAutoStart(List<List<int>> restParts, bool useConeStart, int splitLimit, double totalArea,
            AutoStart1Sync start1Sync = null, bool isStart1 = false)
        {
            int splits = 0;
            bool exceeded = false;
            for (int pi = 0; pi < restParts.Count; ++pi) {
                List<int> comp = restParts[pi];
                int before = charts.Count;
                if (useConeStart) {
                    splits += autoConeCharts(comp, AutoSecondStartConeAngleDeg, splitLimit);
                } else {
                    int budget = Math.Max(1, splitLimit - splits);
                    int used;
                    if (!flattenCharts(comp, budget, LocalFrom, null, out used))
                        charts.AddRange(unfoldToCharts(comp, ref globalUnfoldSteps));

                    // Loose part over distortion limits: try it whole with cones and accept if injective and within limits.
                    bool anyOver = false;
                    for (int ci = before; ci < charts.Count; ++ci) {
                        if (!charts[ci].Info.WithinLimits) { anyOver = true; break; }
                    }
                    if (anyOver) {
                        var attempt = new ConeAttempt { Triangles = comp.Count };
                        var sw = System.Diagnostics.Stopwatch.StartNew();
                        Chart w = flattenCones(comp, attempt);
                        attempt.Milliseconds = sw.Elapsed.TotalMilliseconds;
                        ConeAttempts.Add(attempt);
                        if (w != null) { attempt.Injective = w.Injective; attempt.WithinLimits = w.Info.WithinLimits; }
                        if (w != null && w.Injective && w.Info.WithinLimits) {
                            attempt.Accepted = true;
                            charts.RemoveRange(before, charts.Count - before);
                            charts.Add(w);
                            ConeComponents++;
                            ConeCount += w.Info.Cones;
                        }
                    }
                    splits += Math.Max(0, charts.Count - before - 1);
                }
                if (splits > splitLimit)
                    exceeded = true;
            }
            charts = glueAutoCharts(charts, totalArea, start1Sync, isStart1);
            return exceeded;
        }

        static void mergeNormalCones(Vector3d a, double x, Vector3d b, double y, out Vector3d c, out double h)
        {
            if (x < 0) { c = b; h = y; return; }
            if (y < 0) { c = a; h = x; return; }
            double d = Math.Atan2(a.Cross(b).Length, a.Dot(b));
            if (d + y <= x) { c = a; h = x; return; }
            if (d + x <= y) { c = b; h = y; return; }
            h = 0.5 * (d + x + y);
            if (!(h < Math.PI * 0.5) || !(d > 0)) { c = a; h = Math.PI; return; }
            double w = (h - x) / d;
            c = Math.Sin((1.0 - w) * d) * a + Math.Sin(w * d) * b;
            c.Normalize();
        }

        // Neighbouring triangles joined pair by pair while all normals stay within a cone: narrowest cone and roundest outline first.
        int autoConeCharts(List<int> comp, double angleDeg, int splitLimit)
        {
            int n = comp.Count;
            var ix = new Dictionary<int, int>(n);
            for (int i = 0; i < n; ++i) ix[comp[i]] = i;
            double lim = angleDeg * MathUtil.Deg2Rad;
            var par = new int[n];
            var ver = new int[n];
            var ax = new Vector3d[n];
            var half = new double[n];
            var ar = new double[n];
            var pe = new double[n];
            var nb = new Dictionary<int, double>[n];
            Func<int, int> find = x => {
                while (par[x] != x) { par[x] = par[par[x]]; x = par[x]; }
                return x;
            };
            for (int i = 0; i < n; ++i) {
                par[i] = i;
                int t = comp[i];
                ax[i] = autoNormal[t];
                half[i] = autoArea[t] > 0 ? 0.0 : -1.0;
                ar[i] = autoArea[t];
                nb[i] = new Dictionary<int, double>();
                Index3i te = work.GetTriEdges(t), tn = work.GetTriNeighbourTris(t);
                for (int j = 0; j < 3; ++j) {
                    double l = workEdgeLen(te[j]);
                    pe[i] += l;
                    int o;
                    if (tn[j] >= 0 && ix.TryGetValue(tn[j], out o)) {
                        double prev;
                        nb[i].TryGetValue(o, out prev);
                        nb[i][o] = prev + l;
                    }
                }
            }

            var Q = new SortedSet<(double, int, int, int, int)>();
            Action<int, int> push = (i, j) => {
                if (i > j) { int tmp = i; i = j; j = tmp; }
                Vector3d dummy;
                double h;
                mergeNormalCones(ax[i], half[i], ax[j], half[j], out dummy, out h);
                if (h > lim) return;
                double A = ar[i] + ar[j];
                double P = pe[i] + pe[j] - 2.0 * nb[i][j];
                double roundness = A > 0 ? Math.Min(50.0, P * P / (4.0 * Math.PI * A)) : 0.0;
                Q.Add((Math.Max(h, 0.0) / lim + AutoSecondStartRoundnessWeight * roundness, i, j, ver[i], ver[j]));
            };

            for (int i = 0; i < n; ++i) {
                foreach (int j in nb[i].Keys)
                    if (j > i) push(i, j);
            }
            while (Q.Count > 0) {
                var q = Q.Min;
                Q.Remove(q);
                int i = q.Item2, j = q.Item3;
                if (par[i] != i || par[j] != j || ver[i] != q.Item4 || ver[j] != q.Item5) continue;
                if (nb[i].Count < nb[j].Count) { int tmp = i; i = j; j = tmp; }
                Vector3d nc;
                double nh;
                mergeNormalCones(ax[i], half[i], ax[j], half[j], out nc, out nh);
                ax[i] = nc;
                half[i] = nh;
                pe[i] += pe[j] - 2.0 * nb[i][j];
                ar[i] += ar[j];
                par[j] = i;
                ++ver[i];
                nb[i].Remove(j);
                foreach (var kv in nb[j]) {
                    if (kv.Key == i) continue;
                    double l;
                    nb[i].TryGetValue(kv.Key, out l);
                    nb[i][kv.Key] = l + kv.Value;
                    nb[kv.Key].Remove(j);
                    nb[kv.Key][i] = nb[i][kv.Key];
                }
                nb[j] = null;
                var keys = new List<int>(nb[i].Keys);
                keys.Sort();
                for (int k = 0; k < keys.Count; ++k)
                    push(i, keys[k]);
            }

            var reg = new SortedDictionary<int, List<int>>();
            for (int i = 0; i < n; ++i) {
                int r = find(i);
                List<int> list;
                if (!reg.TryGetValue(r, out list)) reg[r] = list = new List<int>();
                list.Add(comp[i]);
            }
            int n0 = charts.Count;
            var parts = new List<List<int>>(reg.Values);
            var res = new Chart[parts.Count];
            if (!gParallel.SerialOnThisThread && !AutoSerialStarts && parts.Count > 1) {
                System.Threading.Tasks.Parallel.For(0, parts.Count, i => {
                    string unusedErr;
                    res[i] = flattenWithHoles(parts[i], stopAtFirstOverlap: true) ?? flattenDisc(parts[i], out unusedErr, stopAtFirstOverlap: true);
                });
            } else {
                for (int i = 0; i < parts.Count; ++i) {
                    string unusedErr;
                    res[i] = flattenWithHoles(parts[i], stopAtFirstOverlap: true) ?? flattenDisc(parts[i], out unusedErr, stopAtFirstOverlap: true);
                }
            }
            for (int i = 0; i < res.Length; ++i) {
                if (res[i] != null && res[i].Injective && res[i].Info.WithinLimits) {
                    charts.Add(res[i]);
                    continue;
                }
                int used;
                if (!flattenCharts(parts[i], splitLimit, LocalFrom, null, out used))
                    charts.AddRange(unfoldToCharts(parts[i], ref globalUnfoldSteps));
            }
            return charts.Count - n0 - 1;
        }

        double autoSeamScore(IEnumerable<Chart> list)
        {
            double s = 0;
            foreach (Chart c in list) {
                foreach (int e in c.Disc.BoundaryEdgeIndices()) {
                    Index2i ev = c.Disc.GetEdgeV(e);
                    int w = work.FindEdge(c.ToWorkV[ev.a], c.ToWorkV[ev.b]);
                    if (w < 0) continue;
                    Index2i et = work.GetEdgeT(w);
                    if (et.b < 0) continue;
                    bool hid = autoArea[et.a] > 0 && autoArea[et.b] > 0 && autoNormal[et.a].Dot(autoNormal[et.b]) < AutoHiddenSeamCos;
                    s += 0.5 * workEdgeLen(w) * (hid ? AutoSeamScoreHiddenWeight : 1.0);
                }
            }
            return s;
        }

        double autoOverArea(List<Chart> list)
        {
            double a = 0;
            for (int ci = 0; ci < list.Count; ++ci) {
                Chart c = list[ci];
                if (!c.Info.WithinLimits) {
                    for (int k = 0; k < c.ToWorkT.Length; ++k)
                        a += autoArea[c.ToWorkT[k]];
                }
            }
            return a;
        }

        // ---- Step 1: join coincident corners for division ----

        void joinWorkForAuto()
        {
            int nT = work.MaxTriangleID;
            var posMap = new Dictionary<ExactPosKey, int>();
            var cor = new int[3 * nT];
            var nrm = new Vector3d[nT];
            var origTriV = new Index3i[nT];
            foreach (int t in work.TriangleIndices()) {
                nrm[t] = work.GetTriNormal(t);
                Index3i q = work.GetTriangle(t);
                origTriV[t] = new Index3i(workToV[q.a], workToV[q.b], workToV[q.c]);
                for (int j = 0; j < 3; ++j) {
                    var key = new ExactPosKey(work.GetVertex(q[j]));
                    int id;
                    if (!posMap.TryGetValue(key, out id)) {
                        id = posMap.Count;
                        posMap[key] = id;
                    }
                    cor[3 * t + j] = id;
                }
            }

            var par = new int[3 * nT];
            for (int i = 0; i < par.Length; ++i) par[i] = i;
            Func<int, int> find = x => {
                while (par[x] != x) { par[x] = par[par[x]]; x = par[x]; }
                return x;
            };

            var ed = new Dictionary<(int, int), List<int>>();
            var order = new List<(int, int)>();
            foreach (int t in work.TriangleIndices()) {
                int a = cor[3 * t], b = cor[3 * t + 1], c = cor[3 * t + 2];
                if (a == b || b == c || c == a) continue;
                for (int j = 0; j < 3; ++j) {
                    int u = cor[3 * t + j], v = cor[3 * t + (j + 1) % 3];
                    var k = u < v ? (u, v) : (v, u);
                    List<int> list;
                    if (!ed.TryGetValue(k, out list)) {
                        ed[k] = list = new List<int>();
                        order.Add(k);
                    }
                    list.Add(3 * t + j);
                }
            }
            order.Sort((p, q) => p.Item1 != q.Item1 ? p.Item1.CompareTo(q.Item1) : p.Item2.CompareTo(q.Item2));

            var cand = new List<(double, int, int)>();
            var used = new HashSet<int>();
            foreach (var k in order) {
                List<int> list = ed[k];
                if (list.Count < 2) continue;
                cand.Clear();
                for (int i = 0; i < list.Count; ++i) {
                    for (int j = i + 1; j < list.Count; ++j) {
                        int ha = list[i], hb = list[j];
                        if (cor[ha] != cor[hb]) {
                            double score = list.Count == 2 ? 0.0 : -nrm[ha / 3].Dot(nrm[hb / 3]);
                            cand.Add((score, ha, hb));
                        }
                    }
                }
                if (cand.Count == 0) continue;
                cand.Sort((p, q) => {
                    int c0 = p.Item1.CompareTo(q.Item1);
                    if (c0 != 0) return c0;
                    int c1 = p.Item2.CompareTo(q.Item2);
                    return c1 != 0 ? c1 : p.Item3.CompareTo(q.Item3);
                });
                used.Clear();
                for (int ci = 0; ci < cand.Count; ++ci) {
                    int ha = cand[ci].Item2, hb = cand[ci].Item3;
                    if (used.Contains(ha) || used.Contains(hb)) continue;
                    used.Add(ha); used.Add(hb);
                    int ta = ha / 3, ia = ha % 3;
                    int tb = hb / 3, ib = hb % 3;
                    par[find(3 * ta + ia)] = find(3 * tb + (ib + 1) % 3);
                    par[find(3 * ta + (ia + 1) % 3)] = find(3 * tb + ib);
                }
            }

            var joined = new DMesh3(Mesh.HasVertexNormals, Mesh.HasVertexColors, false, Mesh.HasTriangleGroups);
            var idMap = new Dictionary<int, int>();
            var newToV = new List<int>();
            var newToT = new List<int>();
            var newTriInputV = new List<Index3i>();
            bool hasSplitInputV = false;
            Dictionary<(int, int), int> layerCopy = null;
            int[] maskOrder = { 1, 2, 4, 3, 5, 6, 7 };

            foreach (int t in work.TriangleIndices()) {
                Index3i q = work.GetTriangle(t);
                Index3i inV = origTriV[t];
                Index3i r = Index3i.Zero;
                for (int j = 0; j < 3; ++j) {
                    int root = find(3 * t + j);
                    int nv;
                    if (!idMap.TryGetValue(root, out nv)) {
                        nv = joined.AppendVertex(work, q[j]);
                        idMap[root] = nv;
                        newToV.Add(inV[j]);
                    } else if (newToV[nv] != inV[j]) {
                        hasSplitInputV = true;
                    }
                    r[j] = nv;
                }
                int grp = Mesh.HasTriangleGroups ? work.GetTriangleGroup(t) : -1;
                if (joined.AppendTriangle(r, grp) < 0) {
                    if (layerCopy == null)
                        layerCopy = new Dictionary<(int, int), int>();
                    int bestShared = -1, bestLayer = 0, bestMask = 0;
                    for (int layer = 1; layer <= 4 && bestShared < 3; ++layer) {
                        int c0, c1, c2;
                        int l0 = layerCopy.TryGetValue((r.a, layer), out c0) ? c0 : -1;
                        int l1 = layerCopy.TryGetValue((r.b, layer), out c1) ? c1 : -1;
                        int l2 = layerCopy.TryGetValue((r.c, layer), out c2) ? c2 : -1;
                        for (int mi = 0; mi < maskOrder.Length; ++mi) {
                            int mask = maskOrder[mi];
                            bool m0 = (mask & 1) != 0, m1 = (mask & 2) != 0, m2 = (mask & 4) != 0;
                            if ((m0 == m1 && r.a == r.b) || (m1 == m2 && r.b == r.c) || (m2 == m0 && r.c == r.a))
                                continue;
                            int v0 = m0 ? l0 : r.a;
                            int v1 = m1 ? l1 : r.b;
                            int v2 = m2 ? l2 : r.c;
                            if ((v0 >= 0 && v0 == v1) || (v1 >= 0 && v1 == v2) || (v2 >= 0 && v2 == v0))
                                continue;
                            int shared = 0;
                            bool fits = true;
                            for (int e = 0; e < 3; ++e) {
                                int u = e == 0 ? v0 : (e == 1 ? v1 : v2);
                                int v = e == 0 ? v1 : (e == 1 ? v2 : v0);
                                if (u < 0 || v < 0) continue;
                                int eid = joined.FindEdge(u, v);
                                if (eid == DMesh3.InvalidID) continue;
                                Index2i et = joined.GetEdgeT(eid);
                                if (et.b != DMesh3.InvalidID) { fits = false; break; }
                                Index3i ot = joined.GetTriangle(et.a);
                                bool opp = (ot.a == v && ot.b == u) || (ot.b == v && ot.c == u) || (ot.c == v && ot.a == u);
                                if (!opp) { fits = false; break; }
                                shared++;
                            }
                            if (fits && shared > bestShared) {
                                bestShared = shared;
                                bestLayer = layer;
                                bestMask = mask;
                                if (bestShared == 3) break;
                            }
                        }
                    }
                    bool placed = false;
                    if (bestLayer > 0) {
                        Index3i placedTri = r;
                        for (int j = 0; j < 3; ++j) {
                            if (((bestMask >> j) & 1) == 0) continue;
                            var key = (r[j], bestLayer);
                            int nv;
                            if (!layerCopy.TryGetValue(key, out nv)) {
                                nv = joined.AppendVertex(work, q[j]);
                                layerCopy[key] = nv;
                                newToV.Add(inV[j]);
                            } else if (newToV[nv] != inV[j]) {
                                hasSplitInputV = true;
                            }
                            placedTri[j] = nv;
                        }
                        placed = joined.AppendTriangle(placedTri, grp) >= 0;
                    }
                    if (!placed) {
                        for (int j = 0; j < 3; ++j) {
                            int nv = joined.AppendVertex(work, q[j]);
                            newToV.Add(inV[j]);
                            r[j] = nv;
                        }
                        joined.AppendTriangle(r, grp);
                    }
                }
                newToT.Add(workToT[t]);
                newTriInputV.Add(inV);
            }

            work = joined;
            workToV = newToV.ToArray();
            workToT = newToT.ToArray();
            workTriInputV = newTriInputV.ToArray();
            workHasSplitInputVertices = hasSplitInputV;
            ComponentCount = triangleComponents(work).Count;
        }

        // Split any atlas vertex whose incident triangles came from different original input vertex ids.
        void splitJoinedAtlasVertices()
        {
            var rebuilt = new DMesh3(Mesh.HasVertexNormals, Mesh.HasVertexColors, true, Mesh.HasTriangleGroups);
            var uvList = new List<Vector2d>(UV.Length);
            var toVList = new List<int>(AtlasToInputVertex.Length);
            var keyToNewV = new Dictionary<(int, int), int>(AtlasMesh.VertexCount);
            var triList = new List<int>(AtlasMesh.TriangleCount);
            foreach (int at in AtlasMesh.TriangleIndices())
                triList.Add(at);
            triList.Sort();

            for (int i = 0; i < triList.Count; ++i) {
                int at = triList[i];
                Index3i f = AtlasMesh.GetTriangle(at);
                int inT = AtlasToInputTriangle[at];
                Index3i srcF = Mesh.GetTriangle(inT);
                Index3i nf = Index3i.Zero;
                for (int j = 0; j < 3; ++j) {
                    int oldV = f[j];
                    int inV = srcF[j];
                    var key = (oldV, inV);
                    int nv;
                    if (!keyToNewV.TryGetValue(key, out nv)) {
                        nv = rebuilt.AppendVertex(Mesh, inV);
                        rebuilt.SetVertexUV(nv, (Vector2f)UV[oldV]);
                        keyToNewV[key] = nv;
                        uvList.Add(UV[oldV]);
                        toVList.Add(inV);
                    }
                    nf[j] = nv;
                }
                int grp = Mesh.HasTriangleGroups ? Mesh.GetTriangleGroup(inT) : -1;
                rebuilt.AppendTriangle(nf, grp);
            }

            AtlasMesh = rebuilt;
            UV = uvList.ToArray();
            AtlasToInputVertex = toVList.ToArray();
        }

        // ---- Step 2: flat faces ----

        void precomputeAutoWorkGeometry(double totalWorkArea, out double[] triArea, out Vector3d[] triNormal, out List<AutoFlatRegion> flatRegions)
        {
            int maxT = work.MaxTriangleID;
            triArea = new double[maxT];
            triNormal = new Vector3d[maxT];
            foreach (int t in work.TriangleIndices()) {
                Index3i f = work.GetTriangle(t);
                Vector3d a = work.GetVertex(f.a), b = work.GetVertex(f.b), c = work.GetVertex(f.c);
                Vector3d cr = (b - a).Cross(c - a);
                double len = cr.Length;
                triArea[t] = 0.5 * len;
                triNormal[t] = len > 0 ? cr / len : Vector3d.Zero;
            }

            var vis = new bool[maxT];
            flatRegions = new List<AutoFlatRegion>();
            var stack = new Stack<int>();
            foreach (int seed in work.TriangleIndices()) {
                if (!(triArea[seed] > 0) || vis[seed]) continue;
                var reg = new List<int>();
                stack.Push(seed);
                vis[seed] = true;
                double ra = 0.0;
                while (stack.Count > 0) {
                    int u = stack.Pop();
                    reg.Add(u);
                    ra += triArea[u];
                    Index3i te = work.GetTriEdges(u);
                    for (int j = 0; j < 3; ++j) {
                        Index2i et = work.GetEdgeT(te[j]);
                        if (et.b == DMesh3.InvalidID) continue;
                        int v = et.a == u ? et.b : et.a;
                        if (!(triArea[v] > 0) || vis[v]) continue;
                        if (triNormal[u].Dot(triNormal[v]) >= AutoFlatDihedralCos) {
                            vis[v] = true;
                            stack.Push(v);
                        }
                    }
                }
                if (totalWorkArea > 0 && ra > AutoFlatMinAreaShare * totalWorkArea) {
                    reg.Sort();
                    flatRegions.Add(new AutoFlatRegion { Tris = reg, Area = ra });
                }
            }
            flatRegions.Sort((a, b) => a.Tris[0].CompareTo(b.Tris[0]));
        }

        bool isOnePlane(List<int> tris)
        {
            Vector3d n = Vector3d.Zero;
            for (int i = 0; i < tris.Count; ++i)
                n += autoArea[tris[i]] * autoNormal[tris[i]];
            if (!(n.Length > 0)) return false;
            n.Normalize();
            for (int i = 0; i < tris.Count; ++i) {
                int t = tris[i];
                if (autoArea[t] > 0 && autoNormal[t].Dot(n) < AutoFlatPlaneCos)
                    return false;
            }
            return true;
        }

        Chart projectPlanar(List<int> tris)
        {
            int[] sv, st;
            DMesh3 sub = extract(tris, out sv, out st);
            Vector3d n = Vector3d.Zero;
            for (int i = 0; i < tris.Count; ++i)
                n += autoArea[tris[i]] * autoNormal[tris[i]];
            if (!(n.Length > 0)) return null;
            n.Normalize();

            Vector3d ux = Vector3d.Zero;
            double bestLenSq = 0;
            for (int i = 0; i < tris.Count; ++i) {
                Index3i f = work.GetTriangle(tris[i]);
                for (int e = 0; e < 3; ++e) {
                    Vector3d d = work.GetVertex(f[(e + 1) % 3]) - work.GetVertex(f[e]);
                    d -= n * d.Dot(n);
                    if (d.LengthSquared > bestLenSq) {
                        bestLenSq = d.LengthSquared;
                        ux = d;
                    }
                }
            }
            Vector3d vy;
            if (bestLenSq > 0) {
                ux.Normalize();
                vy = n.Cross(ux);
            } else {
                Vector3d.MakePerpVectors(ref n, out ux, out vy);
                vy = n.Cross(ux);
            }
            Vector3d origin = Vector3d.Zero;
            foreach (int v in sub.VertexIndices()) { origin = sub.GetVertex(v); break; }
            var uv = new Vector2d[sub.MaxVertexID];
            foreach (int v in sub.VertexIndices()) {
                Vector3d d = sub.GetVertex(v) - origin;
                uv[v] = new Vector2d(d.Dot(ux), d.Dot(vy));
            }
            var c = new Chart { Disc = sub, ToWorkV = sv, ToWorkT = st };
            c.Info.Triangles = tris.Count;
            evaluate(c, new ParameterizationResult { UV = uv, Distortion = ParameterizationDistortion.Compute(sub, uv) }, "flat");
            return c.Injective ? c : null;
        }

        void markRigidFlatFaces(List<AutoFlatRegion> flat, double totalArea)
        {
            autoRigid = new bool[work.MaxTriangleID];
            for (int ri = 0; ri < flat.Count; ++ri) {
                AutoFlatRegion fr = flat[ri];
                var set = new HashSet<int>(fr.Tris);
                double sharp = 0, all = 0;
                for (int k = 0; k < fr.Tris.Count; ++k) {
                    int t = fr.Tris[k];
                    Index3i te = work.GetTriEdges(t);
                    for (int j = 0; j < 3; ++j) {
                        Index2i et = work.GetEdgeT(te[j]);
                        int o = et.a == t ? et.b : et.a;
                        if (o >= 0 && set.Contains(o)) continue;
                        Index2i ev = work.GetEdgeV(te[j]);
                        double l = work.GetVertex(ev.a).Distance(work.GetVertex(ev.b));
                        all += l;
                        if (o < 0 || autoNormal[t].Dot(autoNormal[o]) < AutoHiddenSeamCos)
                            sharp += l;
                    }
                }
                if (fr.Area > AutoRigidFlatMinAreaShare * totalArea || (fr.Tris.Count > 1 && sharp >= AutoRigidSharpOutlineShare * all)) {
                    for (int k = 0; k < fr.Tris.Count; ++k)
                        autoRigid[fr.Tris[k]] = true;
                }
            }
        }

        List<List<int>> autoConnectedParts(List<int> tris)
        {
            var set = new HashSet<int>(tris);
            var res = new List<List<int>>();
            var st = new Stack<int>();
            for (int i = 0; i < tris.Count; ++i) {
                int seed = tris[i];
                if (!set.Remove(seed)) continue;
                var part = new List<int>();
                st.Push(seed);
                while (st.Count > 0) {
                    int t = st.Pop();
                    part.Add(t);
                    Index3i nb = work.GetTriNeighbourTris(t);
                    for (int j = 0; j < 3; ++j)
                        if (nb[j] >= 0 && set.Remove(nb[j]))
                            st.Push(nb[j]);
                }
                part.Sort();
                res.Add(part);
            }
            res.Sort((a, b) => a[0].CompareTo(b[0]));
            return res;
        }

        // ---- Step 5: glue neighbouring pieces along visible borders ----

        static (int, int) autoPairKey(int a, int b)
        {
            return a < b ? (a, b) : (b, a);
        }

        bool isEdgeWithinCos(int e, double cosLimit)
        {
            Index2i et = work.GetEdgeT(e);
            if (et.b == DMesh3.InvalidID) return false;
            return !(autoArea[et.a] > 0 && autoArea[et.b] > 0 && autoNormal[et.a].Dot(autoNormal[et.b]) < cosLimit);
        }

        double workEdgeLen(int e)
        {
            Index2i ev = work.GetEdgeV(e);
            return work.GetVertex(ev.a).Distance(work.GetVertex(ev.b));
        }

        enum AutoRefitRefusal
        {
            None,
            EarlyOutline,
            OverlapOrFail,
            Mean,
            Stretch,
            Cut,
            Bent
        }

        sealed class AheadEntry
        {
            public Chart M;
            public bool Rigid;
            public int RigidJoinCalls;
            public bool RefitAttempted;
            public AutoRefitRefusal Refusal;
        }

        void recordRefitRefusal(AutoRefitRefusal r)
        {
            switch (r) {
                case AutoRefitRefusal.EarlyOutline: AutoEarlyOutlineRefused++; break;
                case AutoRefitRefusal.Mean: AutoGlueRefusedMean++; break;
                case AutoRefitRefusal.Stretch: AutoGlueRefusedMaxStretch++; break;
                case AutoRefitRefusal.Cut: AutoGlueRefusedCut++; break;
                case AutoRefitRefusal.Bent: AutoGlueRefusedBent++; break;
            }
        }

        List<Chart> glueAutoCharts(List<Chart> input, double totalArea, AutoStart1Sync start1Sync = null, bool isStart1 = false)
        {
            autoGlueWorkTenths = 0;
            AutoGlueRefitLimitHit = false;
            AutoGlueMaxLimitHit = false;
            AutoStart2Rule3Checked = false;
            AutoStart2StoppedEarly = false;
            if (input.Count <= 1) return input;
            double s = Math.Sqrt(totalArea);
            double tol = AutoRigidWeldTolScale * s;
            double minBorder = AutoMinSharedBorderRel * s;

            long refitWorkTenths = AutoGlueRefitWorkLimit <= 0 ? 0L : 10L * AutoGlueRefitWorkLimit;
            long maxWorkTenths = AutoGlueMaxWorkLimit <= 0 ? 0L : 10L * AutoGlueMaxWorkLimit;
            long stopStart2MinTenths = AutoStopStart2MinWork <= 0 ? 0L : 10L * AutoStopStart2MinWork;
            long workTenths = 0;
            bool stopJoining = false;
            bool start2Checked = false;

            var active = new SortedDictionary<int, Chart>();
            var triChart = new int[work.MaxTriangleID];
            int nextId = 0;
            for (int i = 0; i < input.Count; ++i) {
                Chart c = input[i];
                for (int k = 0; k < c.ToWorkT.Length; ++k)
                    triChart[c.ToWorkT[k]] = nextId;
                active[nextId++] = c;
            }

            var pairEdges = new Dictionary<(int, int), List<int>>();
            var pairKeys = new List<(int, int)>();
            var nbrs = new Dictionary<int, SortedSet<int>>();
            foreach (int e in work.EdgeIndices()) {
                Index2i et = work.GetEdgeT(e);
                if (et.b == DMesh3.InvalidID) continue;
                int a = triChart[et.a], b = triChart[et.b];
                if (a == b) continue;
                var k = autoPairKey(a, b);
                List<int> list;
                if (!pairEdges.TryGetValue(k, out list)) {
                    pairEdges[k] = list = new List<int>();
                    pairKeys.Add(k);
                }
                list.Add(e);
            }
            pairKeys.Sort((p, q) => p.Item1 != q.Item1 ? p.Item1.CompareTo(q.Item1) : p.Item2.CompareTo(q.Item2));
            for (int i = 0; i < pairKeys.Count; ++i) {
                var k = pairKeys[i];
                SortedSet<int> na, nb;
                if (!nbrs.TryGetValue(k.Item1, out na)) nbrs[k.Item1] = na = new SortedSet<int>();
                if (!nbrs.TryGetValue(k.Item2, out nb)) nbrs[k.Item2] = nb = new SortedSet<int>();
                na.Add(k.Item2);
                nb.Add(k.Item1);
                pairEdges[k].Sort();
            }

            var boxAreaCache = new Dictionary<Chart, double>();
            Func<Chart, double> getBoxArea = c => {
                double v;
                if (!boxAreaCache.TryGetValue(c, out v)) {
                    v = chartMinBoxArea(c);
                    boxAreaCache[c] = v;
                }
                return v;
            };

            // Round 0: visible borders up to 30 deg, box growth 0.2.
            // Round 1: remaining pairs up to 75 deg, box growth 0.05; edges > 75 deg stay borders.
            for (int phase = 0; phase < 2 && !stopJoining; ++phase) {
                if (!AutoDisableGlueWorkLimit && workTenths > maxWorkTenths) {
                    AutoGlueMaxLimitHit = true;
                    break;
                }
                double visCos = phase == 0 ? AutoHiddenSeamCos : AutoRound2VisibleCos;
                double boxFactor = phase == 0 ? AutoGlueBoxAreaGrowthFactor : AutoRound2BoxAreaGrowthFactor;
                bool useAhead = phase == 0 && !gParallel.SerialOnThisThread && !AutoSerialGlue && Environment.ProcessorCount > 1;
                int aheadLimit = useAhead ? Environment.ProcessorCount : 0;

                var queue = new SortedSet<(double, int, int)>();
                var phaseKeys = new List<(int, int)>(pairEdges.Keys);
                phaseKeys.Sort((p, q) => p.Item1 != q.Item1 ? p.Item1.CompareTo(q.Item1) : p.Item2.CompareTo(q.Item2));
                for (int i = 0; i < phaseKeys.Count; ++i) {
                    var k = phaseKeys[i];
                    double visLen = sharedEdgeLength(pairEdges[k], visCos);
                    if (visLen > minBorder)
                        queue.Add((-visLen, k.Item1, k.Item2));
                }

                var ahead = useAhead ? new Dictionary<(int, int), AheadEntry>() : null;
                var rejBig = new HashSet<(int, int)>();
                var lin = new Dictionary<int, int>();
                Func<int, int> li = id => { int r; return lin.TryGetValue(id, out r) ? r : id; };

                while (queue.Count > 0) {
                    if (!AutoDisableGlueWorkLimit && workTenths > maxWorkTenths) {
                        AutoGlueMaxLimitHit = true;
                        stopJoining = true;
                        break;
                    }
                    if (start1Sync != null && !isStart1 && !AutoDisableStopLosingStart && !start2Checked
                        && workTenths > stopStart2MinTenths) {
                        bool ready = start1Sync.IsDone;
                        if (!ready && workTenths > start1Sync.ReadLiveWorkTenths() * AutoStopStart2WorkRatio) {
                            start1Sync.WaitForStart1();
                            ready = true;
                        }
                        if (ready) {
                            if (!start1Sync.Succeeded) {
                                start2Checked = true;
                            } else if (workTenths > start1Sync.FinalWorkTenths * AutoStopStart2WorkRatio) {
                                start2Checked = true;
                                AutoStart2Rule3Checked = true;
                                double curScore = autoSeamScore(active.Values);
                                if (!(curScore < start1Sync.FinalScore)) {
                                    AutoStart2StoppedEarly = true;
                                    stopJoining = true;
                                    break;
                                }
                            }
                        }
                    }

                    var top = queue.Min;
                    queue.Remove(top);
                    int a = top.Item2, b = top.Item3;
                    Chart A, B;
                    if (!active.TryGetValue(a, out A) || !active.TryGetValue(b, out B))
                        continue;
                    var pk = autoPairKey(a, b);
                    List<int> bord;
                    if (!pairEdges.TryGetValue(pk, out bord))
                        continue;
                    if (!A.Injective || !B.Injective || A.UV == null || B.UV == null)
                        continue;

                    double visLen = sharedEdgeLength(bord, visCos);
                    bool allowRefitPrefetch = AutoDisableGlueWorkLimit || (workTenths <= refitWorkTenths && workTenths <= maxWorkTenths);
                    AheadEntry got = null;
                    if (useAhead) {
                        if (!ahead.TryGetValue(pk, out got)) {
                            var todo = new List<(int, int)> { pk };
                            var busy = new HashSet<int> { a, b };
                            int look = 0;
                            foreach (var t in queue) {
                                if (todo.Count >= aheadLimit || ++look > 16 * aheadLimit) break;
                                int x = t.Item2, y = t.Item3;
                                if (!active.ContainsKey(x) || !active.ContainsKey(y)) continue;
                                var xy = autoPairKey(x, y);
                                AheadEntry h0;
                                if (ahead.TryGetValue(xy, out h0)) {
                                    if (h0.M != null) { busy.Add(x); busy.Add(y); }
                                    continue;
                                }
                                if (busy.Contains(x) || busy.Contains(y)) { busy.Add(x); busy.Add(y); continue; }
                                busy.Add(x); busy.Add(y);
                                Chart cx = active[x], cy = active[y];
                                if (!cx.Injective || !cy.Injective || cx.UV == null || cy.UV == null) continue;
                                todo.Add(xy);
                            }
                            var res = new AheadEntry[todo.Count];
                            Action<int> evalPair = idx => {
                                var pq = todo[idx];
                                Chart P = active[pq.Item1], Q = active[pq.Item2];
                                List<int> bd = pairEdges[pq];
                                var entry = new AheadEntry();
                                entry.M = tryRigidGlue(P, Q, bd, tol, visCos, out entry.RigidJoinCalls);
                                entry.Rigid = entry.M != null;
                                if (!entry.Rigid && allowRefitPrefetch && !rejBig.Contains(autoPairKey(li(pq.Item1), li(pq.Item2)))) {
                                    entry.RefitAttempted = true;
                                    entry.M = tryRefitGlue(P, Q, bd, out entry.Refusal);
                                }
                                res[idx] = entry;
                            };
                            if (todo.Count == 1) evalPair(0);
                            else System.Threading.Tasks.Parallel.For(0, todo.Count, evalPair);
                            for (int idx = 0; idx < res.Length; ++idx)
                                ahead[todo[idx]] = res[idx];
                            got = res[0];
                        }
                        ahead.Remove(pk);
                    }

                    long pairTris = (long)A.ToWorkT.Length + B.ToWorkT.Length;
                    int rigidJoinCalls;
                    Chart M = null;
                    if (got != null) {
                        rigidJoinCalls = got.RigidJoinCalls;
                        if (got.Rigid) M = got.M;
                    } else {
                        M = tryRigidGlue(A, B, bord, tol, visCos, out rigidJoinCalls);
                    }
                    if (rigidJoinCalls > 0) {
                        workTenths += (long)rigidJoinCalls * pairTris;
                        if (isStart1 && start1Sync != null)
                            start1Sync.UpdateLiveWorkTenths(workTenths);
                    }

                    if (M == null) {
                        if (!AutoDisableGlueWorkLimit && (workTenths > refitWorkTenths || workTenths > maxWorkTenths)) {
                            AutoGlueRefitLimitHit = true;
                            continue;
                        }
                        var lkey = autoPairKey(li(a), li(b));
                        if (rejBig.Contains(lkey)) {
                            AutoGlueRefusedCache++;
                            continue;
                        }
                        AutoRefitRefusal refusal;
                        if (got != null && got.RefitAttempted) {
                            AutoRefitAttempts++;
                            M = got.M;
                            refusal = got.Refusal;
                        } else {
                            AutoRefitAttempts++;
                            M = tryRefitGlue(A, B, bord, out refusal);
                        }
                        workTenths += 10L * pairTris;
                        if (isStart1 && start1Sync != null)
                            start1Sync.UpdateLiveWorkTenths(workTenths);
                        if (M == null) {
                            recordRefitRefusal(refusal);
                            rejBig.Add(lkey);
                            continue;
                        }
                    }

                    // Shape refusal 1: longer side > 1.0 * s and > 1.1 * max(longSide(A), longSide(B)).
                    double lsM, mn, mx;
                    Vector2d ax;
                    if (measureChartLongSide(M, s, out lsM, out ax, out mn, out mx) && lsM > AutoGlueMaxLongSide) {
                        double lsA = 0, lsB = 0;
                        measureChartLongSide(A, s, out lsA, out ax, out mn, out mx);
                        measureChartLongSide(B, s, out lsB, out ax, out mn, out mx);
                        if (lsM > AutoGlueLongSideGrowth * Math.Max(lsA, lsB)) {
                            AutoGlueRefusedLongSide++;
                            continue;
                        }
                    }

                    // Shape refusal 2: min-box area growth > boxFactor * s * shared visible border.
                    if (getBoxArea(M) - getBoxArea(A) - getBoxArea(B) > boxFactor * visLen * s) {
                        AutoGlueRefusedBoxArea++;
                        continue;
                    }

                    int id = nextId++;
                    active.Remove(a);
                    active.Remove(b);
                    active[id] = M;
                    for (int k = 0; k < M.ToWorkT.Length; ++k)
                        triChart[M.ToWorkT[k]] = id;
                    lin[id] = A.ToWorkT.Length >= B.ToWorkT.Length ? li(a) : li(b);

                    var mergedNbrs = new SortedSet<int>();
                    SortedSet<int> tmp;
                    if (nbrs.TryGetValue(a, out tmp)) mergedNbrs.UnionWith(tmp);
                    if (nbrs.TryGetValue(b, out tmp)) mergedNbrs.UnionWith(tmp);
                    mergedNbrs.Remove(a);
                    mergedNbrs.Remove(b);
                    nbrs[id] = mergedNbrs;
                    pairEdges.Remove(pk);

                    foreach (int o in mergedNbrs) {
                        var combined = new List<int>();
                        List<int> q;
                        var kao = autoPairKey(a, o);
                        if (pairEdges.TryGetValue(kao, out q)) { combined.AddRange(q); pairEdges.Remove(kao); }
                        var kbo = autoPairKey(b, o);
                        if (pairEdges.TryGetValue(kbo, out q)) { combined.AddRange(q); pairEdges.Remove(kbo); }
                        combined.Sort();
                        var kno = autoPairKey(o, id);
                        pairEdges[kno] = combined;
                        SortedSet<int> no = nbrs[o];
                        no.Remove(a);
                        no.Remove(b);
                        no.Add(id);
                        double newVis = sharedEdgeLength(combined, visCos);
                        if (newVis > minBorder)
                            queue.Add((-newVis, kno.Item1, kno.Item2));
                    }
                    nbrs.Remove(a);
                    nbrs.Remove(b);
                }
            }

            autoGlueWorkTenths = workTenths;
            var result = new List<Chart>(active.Count);
            foreach (var kv in active)
                result.Add(kv.Value);
            return result;
        }

        double sharedEdgeLength(List<int> bord, double cosLimit)
        {
            double sum = 0;
            for (int i = 0; i < bord.Count; ++i)
                if (isEdgeWithinCos(bord[i], cosLimit))
                    sum += workEdgeLen(bord[i]);
            return sum;
        }

        static Dictionary<int, int> workTriIndex(Chart c)
        {
            var d = new Dictionary<int, int>(c.ToWorkT.Length);
            for (int i = 0; i < c.ToWorkT.Length; ++i)
                d[c.ToWorkT[i]] = i;
            return d;
        }

        Index2i discVertsOnWorkEdge(Chart c, Dictionary<int, int> ix, int e)
        {
            Index2i et = work.GetEdgeT(e), ev = work.GetEdgeV(e);
            int dt;
            if (!ix.TryGetValue(et.a, out dt))
                dt = ix[et.b];
            Index3i q = c.Disc.GetTriangle(dt);
            var r = new Index2i(-1, -1);
            for (int j = 0; j < 3; ++j) {
                int wv = c.ToWorkV[q[j]];
                if (wv == ev.a) r.a = q[j];
                if (wv == ev.b) r.b = q[j];
            }
            return r;
        }

        Chart tryRigidGlue(Chart A, Chart B, List<int> bord, double tol, double visCos, out int rigidJoinCalls)
        {
            rigidJoinCalls = 0;
            if (A.ToWorkT.Length < B.ToWorkT.Length) { Chart tmp = A; A = B; B = tmp; }
            var ia = workTriIndex(A);
            var ib = workTriIndex(B);
            int n = bord.Count;
            var ea = new Index2i[n];
            var eb = new Index2i[n];
            for (int i = 0; i < n; ++i) {
                ea[i] = discVertsOnWorkEdge(A, ia, bord[i]);
                eb[i] = discVertsOnWorkEdge(B, ib, bord[i]);
                if (ea[i].a < 0 || ea[i].b < 0 || eb[i].a < 0 || eb[i].b < 0)
                    return null;
            }

            var par = new int[n];
            for (int i = 0; i < n; ++i) par[i] = i;
            Func<int, int> find = x => {
                while (par[x] != x) { par[x] = par[par[x]]; x = par[x]; }
                return x;
            };
            var at = new Dictionary<(int, int), int>();
            for (int i = 0; i < n; ++i) {
                var k0 = (ea[i].a, eb[i].a);
                var k1 = (ea[i].b, eb[i].b);
                int o;
                if (at.TryGetValue(k0, out o)) par[find(i)] = find(o); else at[k0] = i;
                if (at.TryGetValue(k1, out o)) par[find(i)] = find(o); else at[k1] = i;
            }

            var chainMap = new Dictionary<int, List<int>>();
            for (int i = 0; i < n; ++i) {
                if (!isEdgeWithinCos(bord[i], visCos)) continue;
                int root = find(i);
                List<int> list;
                if (!chainMap.TryGetValue(root, out list))
                    chainMap[root] = list = new List<int>();
                list.Add(i);
            }
            var chains = new List<(double, List<int>)>(chainMap.Count);
            foreach (var list in chainMap.Values) {
                double lenSum = 0;
                for (int k = 0; k < list.Count; ++k) {
                    int idx = list[k];
                    lenSum += A.UV[ea[idx].a].Distance(A.UV[ea[idx].b]);
                }
                chains.Add((-lenSum, list));
            }
            chains.Sort((p, q) => p.Item1 != q.Item1 ? p.Item1.CompareTo(q.Item1) : p.Item2[0].CompareTo(q.Item2[0]));

            int tries = Math.Min(3, chains.Count);
            for (int ci = 0; ci < tries; ++ci) {
                List<int> chain = chains[ci].Item2;
                Vector2d ca = Vector2d.Zero, cb = Vector2d.Zero;
                double w = 0;
                for (int k = 0; k < chain.Count; ++k) {
                    int idx = chain[k];
                    double l = A.UV[ea[idx].a].Distance(A.UV[ea[idx].b]);
                    ca += l * (A.UV[ea[idx].a] + A.UV[ea[idx].b]);
                    cb += l * (B.UV[eb[idx].a] + B.UV[eb[idx].b]);
                    w += 2.0 * l;
                }
                if (!(w > 0)) continue;
                ca /= w;
                cb /= w;
                double cs = 0, sn = 0;
                for (int k = 0; k < chain.Count; ++k) {
                    int idx = chain[k];
                    double l = A.UV[ea[idx].a].Distance(A.UV[ea[idx].b]);
                    Vector2d pa0 = A.UV[ea[idx].a] - ca, pb0 = B.UV[eb[idx].a] - cb;
                    Vector2d pa1 = A.UV[ea[idx].b] - ca, pb1 = B.UV[eb[idx].b] - cb;
                    cs += l * (pb0.Dot(pa0) + pb1.Dot(pa1));
                    sn += l * (pb0.Cross(pa0) + pb1.Cross(pa1));
                }
                double r = Math.Sqrt(cs * cs + sn * sn);
                if (!(r > 0)) continue;
                cs /= r;
                sn /= r;

                var bu = new Vector2d[B.UV.Length];
                for (int v = 0; v < bu.Length; ++v) {
                    Vector2d d = B.UV[v] - cb;
                    bu[v] = new Vector2d(cs * d.x - sn * d.y, sn * d.x + cs * d.y) + ca;
                }

                var weld = new Dictionary<int, int>();
                int weldedEdges = 0;
                for (int i = 0; i < n; ++i) {
                    if (A.UV[ea[i].a].Distance(bu[eb[i].a]) > tol || A.UV[ea[i].b].Distance(bu[eb[i].b]) > tol)
                        continue;
                    int o;
                    if ((weld.TryGetValue(eb[i].a, out o) && o != ea[i].a) || (weld.TryGetValue(eb[i].b, out o) && o != ea[i].b))
                        continue;
                    weld[eb[i].a] = ea[i].a;
                    weld[eb[i].b] = ea[i].b;
                    weldedEdges++;
                }
                if (weldedEdges == 0) continue;
                rigidJoinCalls++;
                Chart M = joinRigidCharts(A, B, bu, weld);
                if (M != null) return M;
            }
            return null;
        }

        Chart joinRigidCharts(Chart A, Chart B, Vector2d[] bu, Dictionary<int, int> weld)
        {
            var m = new DMesh3(A.Disc, true);
            if (m.MaxVertexID != A.Disc.VertexCount || m.MaxVertexID != A.ToWorkV.Length || m.MaxTriangleID != A.ToWorkT.Length)
                return null;
            var uv = new List<Vector2d>(A.UV);
            var wv = new List<int>(A.ToWorkV);
            var wt = new List<int>(A.ToWorkT);
            var map = new int[B.Disc.MaxVertexID];
            foreach (int v in B.Disc.VertexIndices()) {
                int existing;
                if (weld.TryGetValue(v, out existing)) {
                    map[v] = existing;
                } else {
                    map[v] = m.AppendVertex(B.Disc.GetVertex(v));
                    uv.Add(bu[v]);
                    wv.Add(B.ToWorkV[v]);
                }
            }
            foreach (int t in B.Disc.TriangleIndices()) {
                Index3i q = B.Disc.GetTriangle(t);
                if (m.AppendTriangle(map[q.a], map[q.b], map[q.c]) < 0)
                    return null;
                wt.Add(B.ToWorkT[t]);
            }
            var M = new Chart { Disc = m, ToWorkV = wv.ToArray(), ToWorkT = wt.ToArray() };
            M.Info.Triangles = wt.Count;
            Vector2d[] uvArr = uv.ToArray();
            var pr = new ParameterizationResult { UV = uvArr, Distortion = ParameterizationDistortion.Compute(m, uvArr) };
            evaluate(M, pr, "glued", stopAtFirstOverlap: true);
            if (!M.Injective) return null;
            if (A.Info.WithinLimits && B.Info.WithinLimits && !M.Info.WithinLimits) return null;
            return M;
        }

        internal bool TestJoinRigidRespectsLimits(DMesh3 discA, Vector2d[] uvA, DMesh3 discB, Vector2d[] uvB, Dictionary<int, int> weld)
        {
            var a = new Chart { Disc = discA, ToWorkV = new int[discA.MaxVertexID], ToWorkT = new int[discA.MaxTriangleID] };
            var b = new Chart { Disc = discB, ToWorkV = new int[discB.MaxVertexID], ToWorkT = new int[discB.MaxTriangleID] };
            for (int i = 0; i < a.ToWorkV.Length; ++i) a.ToWorkV[i] = i;
            for (int i = 0; i < a.ToWorkT.Length; ++i) a.ToWorkT[i] = i;
            for (int i = 0; i < b.ToWorkV.Length; ++i) b.ToWorkV[i] = i + a.ToWorkV.Length;
            for (int i = 0; i < b.ToWorkT.Length; ++i) b.ToWorkT[i] = i + a.ToWorkT.Length;
            a.Info.Triangles = discA.TriangleCount;
            b.Info.Triangles = discB.TriangleCount;
            evaluate(a, new ParameterizationResult { UV = uvA, Distortion = ParameterizationDistortion.Compute(discA, uvA) }, "flat");
            evaluate(b, new ParameterizationResult { UV = uvB, Distortion = ParameterizationDistortion.Compute(discB, uvB) }, "flat");
            return joinRigidCharts(a, b, uvB, weld) != null;
        }

        Chart flattenWithHoles(List<int> tris, bool stopAtFirstOverlap = false, Func<Chart, bool> earlyReject = null)
        {
            int[] sv, st;
            DMesh3 sub = extract(tris, out sv, out st);
            string why;
            if (MeshDiscCut.IsDiscs(sub, out why)) return null;
            MeshBoundaryLoops bl;
            try { bl = new MeshBoundaryLoops(sub); } catch (Exception) { return null; }
            if (bl.Count < 2) return null;

            int outer = 0;
            double bestLen = -1;
            for (int i = 0; i < bl.Count; ++i) {
                double len = 0;
                int[] q = bl[i].Vertices;
                for (int k = 0; k < q.Length; ++k)
                    len += sub.GetVertex(q[k]).Distance(sub.GetVertex(q[(k + 1) % q.Length]));
                if (len > bestLen) { bestLen = len; outer = i; }
            }

            var filled = new DMesh3(sub, true);
            for (int i = 0; i < bl.Count; ++i) {
                if (i == outer) continue;
                int[] q = bl[i].Vertices;
                Vector3d ctr = Vector3d.Zero;
                for (int k = 0; k < q.Length; ++k)
                    ctr += sub.GetVertex(q[k]);
                ctr /= q.Length;
                int nv = filled.AppendVertex(ctr);
                for (int k = 0; k < q.Length; ++k) {
                    if (filled.AppendTriangle(q[(k + 1) % q.Length], q[k], nv) < 0)
                        return null;
                }
            }
            if (!MeshDiscCut.IsDiscs(filled, out why)) return null;
            ParameterizationResult r = new BoundaryFirstFlattening(filled) { ScaleToSurfaceArea = true }.Compute();
            if (!hasMap(r)) return null;
            var uv = new Vector2d[sub.MaxVertexID];
            Array.Copy(r.UV, uv, uv.Length);
            var ch = new Chart { Disc = sub, ToWorkV = sv, ToWorkT = st };
            ch.Info.Triangles = sub.TriangleCount;
            evaluate(ch, new ParameterizationResult { UV = uv, Distortion = ParameterizationDistortion.Compute(sub, uv) }, "bffholes", stopAtFirstOverlap, earlyReject);
            return ch.Injective && ch.Info.WithinLimits ? ch : null;
        }

        double internalCutLength(Chart c, HashSet<int> set)
        {
            double sum = 0;
            foreach (int e in c.Disc.BoundaryEdgeIndices()) {
                Index2i ev = c.Disc.GetEdgeV(e);
                int w = work.FindEdge(c.ToWorkV[ev.a], c.ToWorkV[ev.b]);
                if (w < 0) continue;
                Index2i et = work.GetEdgeT(w);
                if (et.b >= 0 && set.Contains(et.a) && set.Contains(et.b))
                    sum += 0.5 * workEdgeLen(w);
            }
            return sum;
        }

        static double triangleStretch(Chart M, int t)
        {
            Index3i q = M.Disc.GetTriangle(t);
            Vector3d p0 = M.Disc.GetVertex(q.a), e1 = M.Disc.GetVertex(q.b) - p0, e2 = M.Disc.GetVertex(q.c) - p0;
            double l = e1.Length;
            if (!(l > 0)) return 1.0;
            Vector3d x = e1 / l;
            double bx = e2.Dot(x), by = (e2 - bx * x).Length;
            if (!(by > 0)) return 1.0;
            Vector2d u1 = M.UV[q.b] - M.UV[q.a], u2 = M.UV[q.c] - M.UV[q.a];
            Vector2d c1 = u1 / l, c2 = (u2 - bx * c1) / by;
            double E = c1.LengthSquared, G = c2.LengthSquared, F = c1.Dot(c2);
            double r = Math.Sqrt((E - G) * (E - G) + 4.0 * F * F);
            double hi = Math.Sqrt((E + G + r) * 0.5);
            double lo = Math.Sqrt(Math.Max(0.0, (E + G - r) * 0.5));
            return lo > 0 ? Math.Max(hi / lo, Math.Max(hi, 1.0 / lo)) : 1e9;
        }

        // Area-weighted stretch quantile (99%): ignores isolated slivers < 1% of the piece's area.
        double stretchQuantile(Chart M)
        {
            var list = new List<(double, double)>(M.ToWorkT.Length);
            double total = 0;
            for (int i = 0; i < M.ToWorkT.Length; ++i) {
                double a = autoArea[M.ToWorkT[i]];
                if (!(a > 0)) continue;
                list.Add((triangleStretch(M, i), a));
                total += a;
            }
            if (list.Count == 0) return 1.0;
            list.Sort((x, y) => x.Item1.CompareTo(y.Item1));
            double target = AutoRefitStretchQuantile * total * (1.0 - 1e-12);
            double acc = 0;
            for (int i = 0; i < list.Count; ++i) {
                acc += list[i].Item2;
                if (acc >= target)
                    return list[i].Item1;
            }
            return list[list.Count - 1].Item1;
        }

        internal static double TestStretchQuantile(DMesh3 disc, Vector2d[] uv)
        {
            var g = new UVAtlasGenerator(disc);
            int n = disc.TriangleCount;
            var wt = new int[n];
            g.autoArea = new double[disc.MaxTriangleID];
            int k = 0;
            foreach (int t in disc.TriangleIndices()) {
                wt[k++] = t;
                g.autoArea[t] = disc.GetTriArea(t);
            }
            var c = new Chart { Disc = disc, UV = uv, ToWorkT = wt };
            return g.stretchQuantile(c);
        }

        internal static double TestMaxStretch(DMesh3 disc, Vector2d[] uv)
        {
            var c = new Chart { Disc = disc, UV = uv };
            double best = 1.0;
            for (int i = 0; i < disc.TriangleCount; ++i) {
                double st = triangleStretch(c, i);
                if (st > best) best = st;
            }
            return best;
        }

        static void chartMinBoxDims(Vector2d[] pts, out double longSide, out double area)
        {
            if (pts == null || pts.Length < 3) { longSide = 0; area = 0; return; }
            Box2d b = new ContMinBox2(pts, 1e-10, QueryNumberType.QT_DOUBLE, false).MinBox;
            longSide = 2.0 * Math.Max(b.Extent.x, b.Extent.y);
            area = 4.0 * b.Extent.x * b.Extent.y;
        }

        Vector2d[] placePairRigid(Chart A, Chart B, List<int> bord)
        {
            var ia = workTriIndex(A);
            var ib = workTriIndex(B);
            Vector2d ca = Vector2d.Zero, cb = Vector2d.Zero;
            double w = 0;
            var pts = new List<(Vector2d, Vector2d, double)>(2 * bord.Count);
            for (int i = 0; i < bord.Count; ++i) {
                Index2i x = discVertsOnWorkEdge(A, ia, bord[i]);
                Index2i y = discVertsOnWorkEdge(B, ib, bord[i]);
                double l = A.UV[x.a].Distance(A.UV[x.b]);
                pts.Add((A.UV[x.a], B.UV[y.a], l));
                pts.Add((A.UV[x.b], B.UV[y.b], l));
            }
            for (int i = 0; i < pts.Count; ++i) {
                var q = pts[i];
                ca += q.Item3 * q.Item1;
                cb += q.Item3 * q.Item2;
                w += q.Item3;
            }
            if (w > 0) { ca /= w; cb /= w; }
            double cs = 0, sn = 0;
            for (int i = 0; i < pts.Count; ++i) {
                var q = pts[i];
                Vector2d db = q.Item2 - cb;
                Vector2d da = q.Item1 - ca;
                cs += q.Item3 * db.Dot(da);
                sn += q.Item3 * db.Cross(da);
            }
            double r = Math.Sqrt(cs * cs + sn * sn);
            if (r > 0) { cs /= r; sn /= r; } else { cs = 1.0; sn = 0.0; }
            var all = new Vector2d[A.UV.Length + B.UV.Length];
            Array.Copy(A.UV, all, A.UV.Length);
            for (int i = 0; i < B.UV.Length; ++i) {
                Vector2d d = B.UV[i] - cb;
                all[A.UV.Length + i] = new Vector2d(cs * d.x - sn * d.y, sn * d.x + cs * d.y) + ca;
            }
            return all;
        }

        Chart tryRefitGlue(Chart A, Chart B, List<int> bord, out AutoRefitRefusal refusal)
        {
            refusal = AutoRefitRefusal.None;
            double sh = 0;
            for (int i = 0; i < bord.Count; ++i)
                sh += workEdgeLen(bord[i]);

            // Rule D: early rigid least-squares outline refusal (uses 0.2 box factor in both rounds and full sh).
            if (!AutoDisableEarlyOutlineRefusal && A.UV != null && B.UV != null) {
                Vector2d[] all = placePairRigid(A, B, bord);
                double pl, pa, la, ba, lb, bb;
                chartMinBoxDims(all, out pl, out pa);
                chartMinBoxDims(A.UV, out la, out ba);
                chartMinBoxDims(B.UV, out lb, out bb);
                double s = Math.Sqrt(autoTotalArea);
                if (pa - ba - bb > AutoEarlyOutlineAreaFactor * AutoGlueBoxAreaGrowthFactor * sh * s
                    || (pl > AutoEarlyOutlineLongFactor * s && pl > AutoEarlyOutlineLongFactor * AutoGlueLongSideGrowth * Math.Max(la, lb))) {
                    refusal = AutoRefitRefusal.EarlyOutline;
                    return null;
                }
            }

            var tris = new List<int>(A.ToWorkT.Length + B.ToWorkT.Length);
            tris.AddRange(A.ToWorkT);
            tris.AddRange(B.ToWorkT);
            tris.Sort();

            // Rule E: refuse on distortion, p99 stretch, or bent rigid face BEFORE running exact overlap.
            AutoRefitRefusal earlyWhy = AutoRefitRefusal.None;
            Func<Chart, bool> holesEarly = c => {
                ParameterizationDistortion q = c.Info.Distortion;
                return q == null || !(q.MeanConformal <= MaxConformalDistortion) || !(q.MeanAreaDistortion <= MaxAreaDistortion);
            };
            Func<Chart, bool> discEarly = c => {
                ParameterizationDistortion q = c.Info.Distortion;
                if (q == null
                    || !(q.MeanConformal <= AutoRefitMaxConformal) || !(q.MeanAreaDistortion <= AutoRefitMaxArea)
                    || (q.Triangles > 0 && (!(q.MeanConformal <= MaxConformalDistortion) || !(q.MeanAreaDistortion <= MaxAreaDistortion)))) {
                    earlyWhy = AutoRefitRefusal.Mean;
                    return true;
                }
                if (stretchQuantile(c) > AutoRefitMaxStretch) {
                    earlyWhy = AutoRefitRefusal.Stretch;
                    return true;
                }
                double fa0 = 0, bent0 = 0;
                for (int i = 0; i < c.ToWorkT.Length; ++i) {
                    int w = c.ToWorkT[i];
                    if (!autoRigid[w]) continue;
                    fa0 += autoArea[w];
                    if (triangleStretch(c, i) > AutoRefitRigidStretchLimit)
                        bent0 += autoArea[w];
                }
                if (bent0 > AutoRefitRigidBentAreaShare * fa0) {
                    earlyWhy = AutoRefitRefusal.Bent;
                    return true;
                }
                return false;
            };

            string err;
            Chart M = flattenWithHoles(tris, stopAtFirstOverlap: true, earlyReject: holesEarly);
            if (M == null)
                M = flattenDisc(tris, out err, stopAtFirstOverlap: true, earlyReject: discEarly);
            if (M == null || !M.Injective || M.UV == null) {
                refusal = earlyWhy != AutoRefitRefusal.None ? earlyWhy : AutoRefitRefusal.OverlapOrFail;
                return null;
            }
            ParameterizationDistortion d = M.Info.Distortion;
            if (d == null || !M.Info.WithinLimits || !(d.MeanConformal <= AutoRefitMaxConformal) || !(d.MeanAreaDistortion <= AutoRefitMaxArea)) {
                refusal = AutoRefitRefusal.Mean;
                return null;
            }
            if (stretchQuantile(M) > AutoRefitMaxStretch) {
                refusal = AutoRefitRefusal.Stretch;
                return null;
            }
            var sa = new HashSet<int>(A.ToWorkT);
            var sb = new HashSet<int>(B.ToWorkT);
            var sm = new HashSet<int>(tris);
            if (internalCutLength(M, sm) > internalCutLength(A, sa) + internalCutLength(B, sb) + AutoRefitCutAllowance * sh) {
                refusal = AutoRefitRefusal.Cut;
                return null;
            }
            double fa = 0, bent = 0;
            for (int i = 0; i < M.ToWorkT.Length; ++i) {
                int w = M.ToWorkT[i];
                if (!autoRigid[w]) continue;
                fa += autoArea[w];
                if (triangleStretch(M, i) > AutoRefitRigidStretchLimit)
                    bent += autoArea[w];
            }
            if (bent > AutoRefitRigidBentAreaShare * fa) {
                refusal = AutoRefitRefusal.Bent;
                return null;
            }
            return M;
        }

        // ---- Step 6: cut holdback pieces via exact integer min-cut ----

        static double chartMinBoxArea(Chart c)
        {
            if (c.UV == null || c.Disc.VertexCount < 3) return 0;
            var pts = new Vector2d[c.Disc.VertexCount];
            int k = 0;
            foreach (int v in c.Disc.VertexIndices())
                pts[k++] = c.UV[v];
            Box2d box = new ContMinBox2(pts, 1e-10, QueryNumberType.QT_DOUBLE, false).MinBox;
            return 4.0 * box.Extent.x * box.Extent.y;
        }

        List<Chart> cutHoldbackCharts(List<Chart> input, double totalArea)
        {
            if (input.Count == 0 || !(totalArea > 0)) return input;
            double s = Math.Sqrt(totalArea);
            bool many = input.Count > AutoManyChartsThreshold;
            var met = new Dictionary<Chart, (double score, Vector2d ax, double mn, double mx)>(input.Count);

            Action<Chart> scoreChart = c => {
                double ls, mn, mx;
                Vector2d ax;
                if (!measureChartLongSide(c, s, out ls, out ax, out mn, out mx)) {
                    met[c] = (0, Vector2d.AxisX, 0, 0);
                    return;
                }
                double a = 0;
                for (int k = 0; k < c.ToWorkT.Length; ++k)
                    a += autoArea[c.ToWorkT[k]];
                double w = (chartMinBoxArea(c) - a) / totalArea;
                double sc = Math.Max(ls > AutoCutLongSideMin ? ls * ls : 0.0, (!many && w > AutoCutWasteMin) ? w : 0.0);
                met[c] = (sc, ax, mn, mx);
            };

            var cur = new List<Chart>(input);
            List<Chart> bestRes = input;
            double best0 = -1, best = -1;
            int since = 0;
            int maxUnkept = many ? AutoMaxUnkeptCutsMany : AutoMaxUnkeptCuts;
            for (int i = 0; i < cur.Count; ++i)
                scoreChart(cur[i]);

            Func<bool> cutNext = () => {
                while (true) {
                    int bi = -1;
                    double bs = 0;
                    for (int i = 0; i < cur.Count; ++i) {
                        var m = met[cur[i]];
                        if (m.score > bs) { bs = m.score; bi = i; }
                    }
                    if (bi < 0) return false;
                    var q = met[cur[bi]];
                    List<Chart> parts = minCutChart(cur[bi], q.ax, q.mn, q.mx);
                    if (parts != null && cur[bi].Info.WithinLimits && parts.Exists(z => !z.Info.WithinLimits))
                        parts = null;
                    if (parts == null) {
                        met[cur[bi]] = (0, q.ax, q.mn, q.mx);
                        continue;
                    }
                    cur.RemoveAt(bi);
                    cur.InsertRange(bi, parts);
                    for (int i = 0; i < parts.Count; ++i)
                        scoreChart(parts[i]);
                    return true;
                }
            };

            int batchP = (gParallel.SerialOnThisThread || AutoSerialCut) ? 1 : Math.Max(1, Math.Min(Environment.ProcessorCount, many ? 3 : 8));
            double maxCov = (1.0 - 2.0 * Padding) * (1.0 - 2.0 * Padding);
            int made = 0;
            bool more = true, stop = false;
            while (!stop && more && made < AutoMaxCuts) {
                var lists = new List<List<Chart>>(batchP);
                while (lists.Count < batchP && made + lists.Count < AutoMaxCuts && (more = cutNext()))
                    lists.Add(new List<Chart>(cur));
                if (lists.Count == 0) break;
                if (best0 < 0) {
                    best = best0 = quickPackCoverage(input, !many, 0.0, false);
                    if (!(best0 > 0)) break;
                    if (!many && best0 * AutoCutKeepTotalRatio > maxCov)
                        return input;
                }
                var cov = new double[lists.Count];
                double useful = best * (1.0 + AutoCutKeepStepGain);
                bool serialPack = lists.Count > 1 || gParallel.SerialOnThisThread || AutoSerialCut;
                Action<int> evalTrial = k => cov[k] = quickPackCoverage(lists[k], !many, useful, serialPack);
                if (lists.Count == 1) evalTrial(0);
                else System.Threading.Tasks.Parallel.For(0, lists.Count, evalTrial);
                for (int k = 0; k < cov.Length && !stop; ++k) {
                    ++made;
                    if (cov[k] > best * (1.0 + AutoCutKeepStepGain)) {
                        best = cov[k];
                        bestRes = lists[k];
                        since = 0;
                    } else {
                        ++since;
                    }
                    if (since >= maxUnkept)
                        stop = true;
                }
            }

            if (bestRes != input) {
                double ratio;
                if (many) {
                    double baseCov = quickPackCoverage(input, true, 0.0, false);
                    double resCov = quickPackCoverage(bestRes, true, 0.0, false);
                    ratio = baseCov > 0 ? resCov / baseCov : 0;
                } else {
                    ratio = best / best0;
                }
                if (ratio < AutoCutKeepTotalRatio)
                    return input;
            }
            return bestRes;
        }

        double quickPackCoverage(List<Chart> list, bool outline, double usefulCoverage, bool serial)
        {
            DMesh3 atlas; Vector2d[] uv; int[] x1, x2, x3; List<int[]> x4; List<ChartInfo> x5; int x6;
            buildAtlas(list, out atlas, out uv, out x1, out x2, out x3, out x4, out x5, out x6);
            var p = new UVPacker(atlas) { UV = uv, Padding = Padding, ScaleChartsToSurfaceArea = true, Serial = serial };
            ParameterizationResult r = p.Compute();
            if (!r.Succeeded) return 0;
            if (!outline) return p.Coverage;
            var o = new UVOutlinePacker(atlas) {
                UV = uv,
                Padding = Padding,
                ScaleChartsToSurfaceArea = true,
                UseFinerGridForManyCharts = true,
                Serial = serial,
                UsefulCoverage = usefulCoverage
            };
            o.ComputeWithBaseline(p, r, false);
            return Math.Max(p.Coverage, o.Coverage);
        }

        List<Chart> minCutChart(Chart c, Vector2d ax, double mn, double mx)
        {
            DMesh3 m = c.Disc;
            int n = m.TriangleCount;
            if (n < 2 || m.MaxTriangleID != n) return null;
            double peri = 0;
            foreach (int e in m.EdgeIndices()) {
                Index2i ev = m.GetEdgeV(e);
                peri += m.GetVertex(ev.a).Distance(m.GetVertex(ev.b));
            }
            if (!(peri > 0)) return null;

            List<Chart> best = null;
            double bestCost = double.PositiveInfinity;
            for (int bi = 0; bi < AutoCutBands.Length; ++bi) {
                double band = AutoCutBands[bi];
                double lo = mn + band * (mx - mn);
                double hi = mx - band * (mx - mn);
                var side = new int[n];
                bool any0 = false, any1 = false;
                for (int t = 0; t < n; ++t) {
                    Index3i f = m.GetTriangle(t);
                    double p = (c.UV[f.a] + c.UV[f.b] + c.UV[f.c]).Dot(ax) / 3.0;
                    if (p < lo) { side[t] = 0; any0 = true; }
                    else if (p > hi) { side[t] = 1; any1 = true; }
                    else side[t] = -1;
                }
                if (!any0 || !any1) continue;

                var head = new List<int>[n + 2];
                for (int i = 0; i < n + 2; ++i) head[i] = new List<int>();
                var to = new List<int>();
                var cap = new List<long>();
                Action<int, int, long, long> addEdge = (u, v, cf, cr) => {
                    head[u].Add(to.Count); to.Add(v); cap.Add(cf);
                    head[v].Add(to.Count); to.Add(u); cap.Add(cr);
                };
                for (int t = 0; t < n; ++t) {
                    if (side[t] == 0) addEdge(n, t, long.MaxValue / 4, 0);
                    else if (side[t] == 1) addEdge(t, n + 1, long.MaxValue / 4, 0);
                }
                foreach (int e in m.EdgeIndices()) {
                    Index2i et = m.GetEdgeT(e);
                    if (et.b < 0) continue;
                    int wa = c.ToWorkT[et.a], wb = c.ToWorkT[et.b];
                    bool hidden = autoArea[wa] > 0 && autoArea[wb] > 0 && autoNormal[wa].Dot(autoNormal[wb]) < AutoHiddenSeamCos;
                    Index2i ev = m.GetEdgeV(e);
                    double el = m.GetVertex(ev.a).Distance(m.GetVertex(ev.b));
                    long w = 1 + (long)Math.Round(el / peri * (hidden ? AutoCutHiddenCapacityFactor : 1.0) * (1L << 40));
                    addEdge(et.a, et.b, w, w);
                }

                // Exact integer Dinic max-flow (iterative DFS to avoid stack overflow on large charts).
                var lev = new int[n + 2];
                var it = new int[n + 2];
                var bfsQ = new Queue<int>();
                var path = new List<int>();
                double flow = 0;
                while (true) {
                    for (int i = 0; i < n + 2; ++i) { lev[i] = -1; it[i] = 0; }
                    bfsQ.Clear();
                    bfsQ.Enqueue(n);
                    lev[n] = 0;
                    while (bfsQ.Count > 0) {
                        int u = bfsQ.Dequeue();
                        List<int> hu = head[u];
                        for (int idx = 0; idx < hu.Count; ++idx) {
                            int k = hu[idx];
                            if (cap[k] > 0 && lev[to[k]] < 0) {
                                lev[to[k]] = lev[u] + 1;
                                bfsQ.Enqueue(to[k]);
                            }
                        }
                    }
                    if (lev[n + 1] < 0) break;
                    path.Clear();
                    int v = n;
                    while (true) {
                        if (v == n + 1) {
                            long f = long.MaxValue;
                            for (int i = 0; i < path.Count; ++i)
                                if (cap[path[i]] < f) f = cap[path[i]];
                            flow += f;
                            int first = -1;
                            for (int i = 0; i < path.Count; ++i) {
                                cap[path[i]] -= f;
                                cap[path[i] ^ 1] += f;
                                if (first < 0 && cap[path[i]] == 0) first = i;
                            }
                            v = to[path[first] ^ 1];
                            path.RemoveRange(first, path.Count - first);
                            continue;
                        }
                        bool adv = false;
                        List<int> hv = head[v];
                        for (; it[v] < hv.Count; ++it[v]) {
                            int k = hv[it[v]];
                            if (cap[k] > 0 && lev[to[k]] == lev[v] + 1) {
                                path.Add(k);
                                v = to[k];
                                adv = true;
                                break;
                            }
                        }
                        if (adv) continue;
                        if (v == n) break;
                        lev[v] = -2;
                        int back = path[path.Count - 1];
                        path.RemoveAt(path.Count - 1);
                        v = to[back ^ 1];
                        ++it[v];
                    }
                }
                if (!(flow < bestCost)) continue;

                var inS = new bool[n];
                for (int t = 0; t < n; ++t) inS[t] = lev[t] >= 0;
                var seen = new bool[n];
                var parts = new List<Chart>();
                var st = new Stack<int>();
                for (int s0 = 0; s0 < n; ++s0) {
                    if (seen[s0]) continue;
                    var list = new List<int>();
                    st.Push(s0);
                    seen[s0] = true;
                    while (st.Count > 0) {
                        int t = st.Pop();
                        list.Add(t);
                        Index3i nb = m.GetTriNeighbourTris(t);
                        for (int j = 0; j < 3; ++j) {
                            if (nb[j] >= 0 && !seen[nb[j]] && inS[nb[j]] == inS[t]) {
                                seen[nb[j]] = true;
                                st.Push(nb[j]);
                            }
                        }
                    }
                    list.Sort();
                    parts.Add(subChart(c, list, "cut"));
                }
                if (parts.Count > 1 && parts.TrueForAll(q => q.Injective)) {
                    best = parts;
                    bestCost = flow;
                }
            }
            return best;
        }

        Chart subChart(Chart c, List<int> discTris, string method)
        {
            var m = new DMesh3();
            var map = new Dictionary<int, int>();
            var uv = new List<Vector2d>();
            var wv = new List<int>();
            var wt = new List<int>(discTris.Count);
            for (int i = 0; i < discTris.Count; ++i) {
                int t = discTris[i];
                Index3i q = c.Disc.GetTriangle(t);
                Index3i nr = Index3i.Zero;
                for (int j = 0; j < 3; ++j) {
                    int id;
                    if (!map.TryGetValue(q[j], out id)) {
                        id = m.AppendVertex(c.Disc.GetVertex(q[j]));
                        map[q[j]] = id;
                        uv.Add(c.UV[q[j]]);
                        wv.Add(c.ToWorkV[q[j]]);
                    }
                    nr[j] = id;
                }
                m.AppendTriangle(nr);
                wt.Add(c.ToWorkT[t]);
            }
            var sub = new Chart { Disc = m, ToWorkV = wv.ToArray(), ToWorkT = wt.ToArray() };
            sub.Info.Triangles = wt.Count;
            Vector2d[] uvArr = uv.ToArray();
            evaluate(sub, new ParameterizationResult { UV = uvArr, Distortion = ParameterizationDistortion.Compute(m, uvArr) }, method);
            return sub;
        }

        // ---- Step 7: peel triangles whose stored float UVs still invert, collapse, or overlap ----

        List<Chart> peelRoundingDefects(out bool anyChanged)
        {
            UVOverlap ov = UVOverlap.Compute(AtlasMesh, storedUV(UV), int.MaxValue);
            var bad = new HashSet<int>(ov.InvertedTriangleIds);
            for (int i = 0; i < ov.DegenerateTriangleIds.Count; ++i) {
                int t = ov.DegenerateTriangleIds[i];
                if (AtlasMesh.GetTriArea(t) > 0)
                    bad.Add(t);
            }
            var pairs = new List<Index2i>(ov.Pairs);
            pairs.Sort((p, q) => p.a != q.a ? p.a.CompareTo(q.a) : p.b.CompareTo(q.b));
            for (int i = 0; i < pairs.Count; ++i) {
                Index2i p = pairs[i];
                if (bad.Contains(p.a) || bad.Contains(p.b)) continue;
                double aa = AtlasMesh.GetTriArea(p.a);
                double ab = AtlasMesh.GetTriArea(p.b);
                if (aa < ab || (aa == ab && p.a < p.b))
                    bad.Add(p.a);
                else
                    bad.Add(p.b);
            }

            anyChanged = false;
            var res = new List<Chart>(charts.Count);
            var pieceRes = new List<Chart>();
            var st = new Stack<int>();
            for (int ci = 0; ci < charts.Count; ++ci) {
                Chart c = charts[ci];
                int[] d = discToAtlasT[ci];
                bool any = false;
                for (int i = 0; i < d.Length; ++i)
                    if (bad.Contains(d[i])) { any = true; break; }
                if (!any || c.Disc.TriangleCount < 2) {
                    res.Add(c);
                    continue;
                }
                pieceRes.Clear();
                bool pieceAborted = false;
                var seen = new bool[c.Disc.MaxTriangleID];
                foreach (int s0 in c.Disc.TriangleIndices()) {
                    if (seen[s0]) continue;
                    var list = new List<int>();
                    st.Push(s0);
                    seen[s0] = true;
                    bool isBad = bad.Contains(d[s0]);
                    while (st.Count > 0) {
                        int t = st.Pop();
                        list.Add(t);
                        if (isBad) break;
                        Index3i nb = c.Disc.GetTriNeighbourTris(t);
                        for (int j = 0; j < 3; ++j) {
                            if (nb[j] >= 0 && !seen[nb[j]] && !bad.Contains(d[nb[j]])) {
                                seen[nb[j]] = true;
                                st.Push(nb[j]);
                            }
                        }
                    }
                    list.Sort();
                    if (isBad) {
                        var w1 = new List<int> { c.ToWorkT[s0] };
                        Chart q = projectPlanar(w1);
                        if (q != null) pieceRes.Add(q);
                        else pieceRes.AddRange(splitToSingleTriangleCharts(w1));
                        continue;
                    }
                    Chart peeled = subChart(c, list, "peeled");
                    if (!peeled.Info.WithinLimits && c.Info.WithinLimits) {
                        pieceAborted = true;
                        break;
                    }
                    pieceRes.Add(peeled);
                }
                if (pieceAborted) {
                    res.Add(c);
                } else {
                    res.AddRange(pieceRes);
                    anyChanged = true;
                }
            }
            return res;
        }
    }
}
