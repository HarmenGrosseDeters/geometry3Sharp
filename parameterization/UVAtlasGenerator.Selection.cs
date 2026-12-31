// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;

namespace g3
{
    public partial class UVAtlasGenerator
    {
        const double FlatDihedralCos = 0.9999984769132877; // cos(0.1 deg)
        static double FlatMinAreaShare = env("UVC_FS", 0.001);
        const double HiddenSeamDeg = 30.0;
        const double SelectionTexBand = 1.10;
        const int SelectionEstResolution = 1024;
        const double SelectionTieTol = 1e-9;

        struct FlatRegion
        {
            public List<int> Tris;
            public double Area;
        }

        struct InteriorWorkEdge
        {
            public int Ta;
            public int Tb;
            public double Len;
            public bool Hidden;
        }

        internal struct CandidateMetrics
        {
            public bool Usable;
            public bool IsSuccess;
            public bool PaddingLowered;
            public int FloatRoundingDefects;
            public double EstTexRms;
            public double CutFlatAreaShare;
            public double EstSeamVis;
        }

        sealed class CandidateState
        {
            public string Name;
            public PackSnapshot Pack;
            public List<ConeAttempt> ConeAttempts;
            public int ConeCount;
            public int ConeComponents;
            public int ChartLimit;
            public int RepairPasses;
            public int SlimSkipped;
            public int DistanceSplits;
            public int AheadUsed;
            public bool LimitStopped;
            public long GlobalUnfoldSteps;
            public CandidateMetrics Metrics;
        }

        void resetCandidateState()
        {
            Status = UVAtlasStatus.Success;
            Error = null;
            AtlasMesh = null;
            UV = null;
            ChartLimit = MaxCharts;
            limitStopped = false;
            UsedOutlinePacking = false;
            MergedChartCount = 0;
            globalUnfoldSteps = 0;
            ChartCount = ChartsOverLimit = ConeCount = ConeComponents = CollapsedTriangleCount = ZeroAreaInputTriangles = FloatRoundingDefects = UnfoldedChartCount = RepairPasses = 0;
            SlimSkipped = DistanceSplits = AheadUsed = 0;
            SeamLength = 0;
            Coverage = 0;
            AchievedPadding = 0;
            PaddingLowered = false;
            Charts = new List<ChartInfo>();
            ConeAttempts = new List<ConeAttempt>();
            Overlap = null;
            Distortion = null;
            StoredOverlap = null;
            AtlasToInputVertex = AtlasToInputTriangle = TriangleChart = null;
            charts = new List<Chart>();
            preSplitCharts = null;
            discToAtlasT = null;
        }

        CandidateState captureCandidateState(string name, bool forcedFail, double[] triArea, Vector3d[] triNormal,
            double totalWorkArea, double workDiag, List<FlatRegion> flatRegions, List<InteriorWorkEdge> interiorEdges)
        {
            bool usable = !forcedFail
                && (Status == UVAtlasStatus.Success || Status == UVAtlasStatus.DistortionLimitExceeded || Status == UVAtlasStatus.ChartLimitExceeded)
                && AtlasMesh != null && UV != null && Overlap != null
                && Overlap.OverlappingPairs == 0 && Overlap.InvertedTriangles == 0 && CollapsedTriangleCount == 0;

            var m = new CandidateMetrics {
                Usable = usable,
                IsSuccess = usable && Status == UVAtlasStatus.Success,
                PaddingLowered = usable && PaddingLowered,
                FloatRoundingDefects = usable ? FloatRoundingDefects : int.MaxValue,
                EstTexRms = double.NaN,
                CutFlatAreaShare = double.NaN,
                EstSeamVis = double.NaN
            };
            if (usable)
                evaluateCandidateMetrics(ref m, triArea, triNormal, totalWorkArea, workDiag, flatRegions, interiorEdges);

            return new CandidateState {
                Name = name,
                Pack = saveSnapshot(false, false, Status == UVAtlasStatus.Failed ? Error : null),
                ConeAttempts = ConeAttempts,
                ConeCount = ConeCount,
                ConeComponents = ConeComponents,
                ChartLimit = ChartLimit,
                RepairPasses = RepairPasses,
                SlimSkipped = SlimSkipped,
                DistanceSplits = DistanceSplits,
                AheadUsed = AheadUsed,
                LimitStopped = limitStopped,
                GlobalUnfoldSteps = globalUnfoldSteps,
                Metrics = m
            };
        }

        void applyCandidateState(CandidateState s)
        {
            bool unusedDirty, unusedOverflow;
            string unusedErr;
            restoreSnapshot(s.Pack, out unusedDirty, out unusedOverflow, out unusedErr);
            ConeAttempts = s.ConeAttempts;
            ConeCount = s.ConeCount;
            ConeComponents = s.ConeComponents;
            ChartLimit = s.ChartLimit;
            RepairPasses = s.RepairPasses;
            SlimSkipped = s.SlimSkipped;
            DistanceSplits = s.DistanceSplits;
            AheadUsed = s.AheadUsed;
            limitStopped = s.LimitStopped;
            globalUnfoldSteps = s.GlobalUnfoldSteps;
            SelectedCandidate = s.Name;
        }

        /// <summary>
        /// Pure R2b+FRD selector comparing flatMerge (index 0) and after (index 1).
        /// Returns 0 for flatMerge, 1 for after, or -1 if neither is usable.
        /// </summary>
        internal static int SelectCandidateIndex(in CandidateMetrics flat, in CandidateMetrics after)
        {
            if (!flat.Usable && !after.Usable)
                return -1;
            if (flat.Usable && !after.Usable)
                return 0;
            if (!flat.Usable && after.Usable)
                return 1;

            // Step 0: Success (all charts within distortion limits) beats DistortionLimitExceeded.
            if (flat.IsSuccess != after.IsSuccess)
                return flat.IsSuccess ? 0 : 1;

            // Step 0b: keep requested padding when one candidate had to lower it.
            if (flat.PaddingLowered != after.PaddingLowered)
                return flat.PaddingLowered ? 1 : 0;

            // Step 1 (FRD filter): defect-free stored float UVs beat maps with rounding defects.
            bool flatZero = flat.FloatRoundingDefects == 0;
            bool afterZero = after.FloatRoundingDefects == 0;
            if (flatZero != afterZero)
                return flatZero ? 0 : 1;

            // Step 2: keep candidates within 10% of the lowest analytical bilinear texture error.
            bool flatFin = MathUtil.IsFinite(flat.EstTexRms);
            bool afterFin = MathUtil.IsFinite(after.EstTexRms);
            if (flatFin && afterFin) {
                double minRms = Math.Min(flat.EstTexRms, after.EstTexRms);
                double bandLimit = SelectionTexBand * minRms;
                bool flatIn = flat.EstTexRms <= bandLimit;
                bool afterIn = after.EstTexRms <= bandLimit;
                if (flatIn != afterIn)
                    return flatIn ? 0 : 1;
            } else if (flatFin != afterFin) {
                return flatFin ? 0 : 1;
            }

            // Step 3 (R2b): smallest area share of cut flat regions (> 0.1% area, dihedral <= 0.1 deg).
            if (MathUtil.IsFinite(flat.CutFlatAreaShare) && MathUtil.IsFinite(after.CutFlatAreaShare)) {
                double dFlat = flat.CutFlatAreaShare - after.CutFlatAreaShare;
                if (Math.Abs(dFlat) > SelectionTieTol)
                    return dFlat < 0 ? 0 : 1;
            }

            // Step 4: shortest visible seams (interior edges bent <= 30 deg, normalized by sqrt(totalWorkArea)).
            if (MathUtil.IsFinite(flat.EstSeamVis) && MathUtil.IsFinite(after.EstSeamVis)) {
                double dSeam = flat.EstSeamVis - after.EstSeamVis;
                if (Math.Abs(dSeam) > SelectionTieTol)
                    return dSeam < 0 ? 0 : 1;
            }

            // Step 5: lowest estimated texture error.
            if (flatFin && afterFin) {
                double dRms = flat.EstTexRms - after.EstTexRms;
                if (Math.Abs(dRms) > SelectionTieTol)
                    return dRms < 0 ? 0 : 1;
            }

            // Step 6: tie-break toward flatMerge.
            return 0;
        }

        static double bilinearMse1D(double u)
        {
            if (!MathUtil.IsFinite(u) || u < 0)
                return 5.0 / 6.0;
            if (u < 1e-3) {
                double u2 = u * u;
                return u2 * u2 / 240.0 - u2 * u2 * u2 / 6048.0;
            }
            double c = Math.Cos(u);
            double v = (5.0 + c) / 6.0 - 2.0 * (1.0 - c) / (u * u);
            return v < 0 ? 0 : v;
        }

        void evaluateCandidateMetrics(ref CandidateMetrics m, double[] triArea, Vector3d[] triNormal,
            double totalWorkArea, double workDiag, List<FlatRegion> flatRegions, List<InteriorWorkEdge> interiorEdges)
        {
            int maxWT = work.MaxTriangleID;
            var workTriChart = new int[maxWT];
            var workTriAtlas = new int[maxWT];
            for (int i = 0; i < maxWT; ++i) {
                workTriChart[i] = -1;
                workTriAtlas[i] = -1;
            }

            double kWave = workDiag > 0 ? (2.0 * Math.PI / (workDiag / 100.0)) : 0.0;
            double weightedMse = 0.0;
            double areaSum = 0.0;

            for (int ci = 0; ci < charts.Count; ++ci) {
                Chart c = charts[ci];
                int[] dToA = discToAtlasT[ci];
                DMesh3 disc = c.Disc;
                foreach (int dt in disc.TriangleIndices()) {
                    int wt = c.ToWorkT[dt];
                    int at = dToA[dt];
                    workTriChart[wt] = ci;
                    workTriAtlas[wt] = at;

                    double a3 = triArea[wt];
                    if (!(a3 > 0))
                        continue;
                    areaSum += a3;
                    if (!(kWave > 0))
                        continue;

                    Index3i wi = work.GetTriangle(wt);
                    Vector3d p0 = work.GetVertex(wi.a), p1 = work.GetVertex(wi.b), p2 = work.GetVertex(wi.c);
                    Vector3d d1 = p1 - p0, d2 = p2 - p0;
                    double x1 = d1.Length;
                    if (!(x1 > 0)) {
                        weightedMse += a3 * (5.0 / 6.0);
                        continue;
                    }
                    Vector3d e1 = d1 / x1;
                    Vector3d e2 = triNormal[wt].Cross(e1);
                    double x2 = d2.Dot(e1);
                    double y2 = d2.Dot(e2);
                    if (!(Math.Abs(y2) > 0)) {
                        weightedMse += a3 * (5.0 / 6.0);
                        continue;
                    }

                    Index3i fa = AtlasMesh.GetTriangle(at);
                    Vector2d u0 = UV[fa.a], u1 = UV[fa.b], u2 = UV[fa.c];
                    Vector2d qv1 = u1 - u0, qv2 = u2 - u0;
                    double ja = qv1.x / x1, jc = qv1.y / x1;
                    double jb = (qv2.x - ja * x2) / y2, jd = (qv2.y - jc * x2) / y2;
                    double eTerm = 0.5 * (ja * ja + jc * jc + jb * jb + jd * jd);
                    double det = Math.Abs(ja * jd - jb * jc);
                    double discSq = Math.Sqrt(Math.Max(0.0, eTerm * eTerm - det * det));
                    double s1 = Math.Sqrt(Math.Max(0.0, eTerm + discSq));
                    double s2 = Math.Sqrt(Math.Max(0.0, eTerm - discSq));

                    double e1Sq = s1 > 1e-12 ? bilinearMse1D(kWave / (SelectionEstResolution * s1)) : 5.0 / 6.0;
                    double e2Sq = s2 > 1e-12 ? bilinearMse1D(kWave / (SelectionEstResolution * s2)) : 5.0 / 6.0;
                    weightedMse += a3 * 0.5 * (e1Sq + e2Sq);
                }
            }

            m.EstTexRms = areaSum > 0 ? 0.25 * Math.Sqrt(weightedMse / areaSum) : double.NaN;

            // Area share of cut flat regions (> 0.1% area, dihedral <= 0.1 deg).
            double cutFlatArea = 0.0;
            if (totalWorkArea > 0 && flatRegions != null) {
                for (int ri = 0; ri < flatRegions.Count; ++ri) {
                    List<int> tris = flatRegions[ri].Tris;
                    int firstChart = -1;
                    bool split = false;
                    for (int k = 0; k < tris.Count; ++k) {
                        int ch = workTriChart[tris[k]];
                        if (k == 0)
                            firstChart = ch;
                        else if (ch != firstChart) {
                            split = true;
                            break;
                        }
                    }
                    if (split)
                        cutFlatArea += flatRegions[ri].Area;
                }
            }
            m.CutFlatAreaShare = totalWorkArea > 0 ? cutFlatArea / totalWorkArea : 0.0;

            // Visible seams (interior edges bent <= 30 deg, normalized by sqrt(totalWorkArea)).
            double seamVis = 0.0;
            if (interiorEdges != null) {
                for (int i = 0; i < interiorEdges.Count; ++i) {
                    InteriorWorkEdge e = interiorEdges[i];
                    if (e.Hidden)
                        continue;
                    int ata = workTriAtlas[e.Ta];
                    int atb = workTriAtlas[e.Tb];
                    if (ata < 0 || atb < 0)
                        continue;
                    Index3i fa = AtlasMesh.GetTriangle(ata);
                    Index3i fb = AtlasMesh.GetTriangle(atb);
                    int shared = 0;
                    for (int a = 0; a < 3; ++a)
                        for (int b = 0; b < 3; ++b)
                            if (fa[a] == fb[b]) shared++;
                    if (shared < 2)
                        seamVis += e.Len;
                }
            }
            double sqrtA = totalWorkArea > 0 ? Math.Sqrt(totalWorkArea) : 1.0;
            m.EstSeamVis = seamVis / sqrtA;
        }

        void precomputeWorkGeometry(double totalWorkArea, out double[] triArea, out Vector3d[] triNormal,
            out List<FlatRegion> flatRegions, out List<InteriorWorkEdge> interiorEdges)
        {
            int maxT = work.MaxTriangleID;
            triArea = new double[maxT];
            triNormal = new Vector3d[maxT];
            foreach (int wt in work.TriangleIndices()) {
                Index3i f = work.GetTriangle(wt);
                Vector3d cr = (work.GetVertex(f.b) - work.GetVertex(f.a)).Cross(work.GetVertex(f.c) - work.GetVertex(f.a));
                double l = cr.Length;
                if (l > 0) {
                    triArea[wt] = 0.5 * l;
                    triNormal[wt] = cr / l;
                }
            }

            var vis = new bool[maxT];
            flatRegions = new List<FlatRegion>();
            var stack = new Stack<int>();
            foreach (int seed in work.TriangleIndices()) {
                if (!(triArea[seed] > 0) || vis[seed])
                    continue;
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
                        if (et.b == DMesh3.InvalidID)
                            continue;
                        int v = et.a == u ? et.b : et.a;
                        if (!(triArea[v] > 0) || vis[v])
                            continue;
                        if (triNormal[u].Dot(triNormal[v]) >= FlatDihedralCos) {
                            vis[v] = true;
                            stack.Push(v);
                        }
                    }
                }
                if (totalWorkArea > 0 && ra > FlatMinAreaShare * totalWorkArea || (FMIN2 && reg.Count > 1)) {
                    reg.Sort();
                    flatRegions.Add(new FlatRegion { Tris = reg, Area = ra });
                }
            }
            flatRegions.Sort((a, b) => a.Tris[0].CompareTo(b.Tris[0]));

            double cosHidden = Math.Cos(HiddenSeamDeg * Math.PI / 180.0);
            interiorEdges = new List<InteriorWorkEdge>();
            foreach (int eid in work.EdgeIndices()) {
                Index2i et = work.GetEdgeT(eid);
                if (et.b == DMesh3.InvalidID)
                    continue;
                Index2i ev = work.GetEdgeV(eid);
                double len = work.GetVertex(ev.a).Distance(work.GetVertex(ev.b));
                bool hidden = triArea[et.a] > 0 && triArea[et.b] > 0 && triNormal[et.a].Dot(triNormal[et.b]) < cosHidden;
                interiorEdges.Add(new InteriorWorkEdge { Ta = et.a, Tb = et.b, Len = len, Hidden = hidden });
            }
        }

        bool buildFlatMergeCharts(int localFrom, double totalWorkArea, List<FlatRegion> flatRegions)
        {
            if (flatRegions.Count > MaxCharts)
                return false;

            var isFlat = new bool[work.MaxTriangleID];
            var flatCharts = new List<Chart>(flatRegions.Count);

            for (int ri = 0; ri < flatRegions.Count; ++ri) {
                List<int> regTris = flatRegions[ri].Tris;
                Vector3d avgN = Vector3d.Zero;
                for (int k = 0; k < regTris.Count; ++k) {
                    Index3i f = work.GetTriangle(regTris[k]);
                    avgN += (work.GetVertex(f.b) - work.GetVertex(f.a)).Cross(work.GetVertex(f.c) - work.GetVertex(f.a));
                }
                if (!(avgN.Length > 0))
                    continue;
                avgN.Normalize();

                // Intrinsic plane basis from the longest edge of the region projected perpendicular to avgN
                // (rotation-invariant up to sign; falls back to MakePerpVectors if degenerate).
                Vector3d uAx = Vector3d.Zero;
                double bestLenSqr = 0.0;
                for (int k = 0; k < regTris.Count; ++k) {
                    Index3i f = work.GetTriangle(regTris[k]);
                    for (int e = 0; e < 3; ++e) {
                        Vector3d p0 = work.GetVertex(f[e]);
                        Vector3d p1 = work.GetVertex(f[(e + 1) % 3]);
                        Vector3d d = p1 - p0;
                        d -= avgN * d.Dot(avgN);
                        double ls = d.LengthSquared;
                        if (ls > bestLenSqr) {
                            bestLenSqr = ls;
                            uAx = d;
                        }
                    }
                }
                Vector3d vAx;
                if (bestLenSqr > 0.0) {
                    uAx.Normalize();
                    vAx = avgN.Cross(uAx);
                } else {
                    Vector3d.MakePerpVectors(ref avgN, out uAx, out vAx);
                    vAx = avgN.Cross(uAx);
                }

                int[] subToWorkV, subToWorkT;
                DMesh3 sub = extract(regTris, out subToWorkV, out subToWorkT);
                var bnd = new MeshBoundaryLoops(sub);
                DMesh3 disc = sub;
                int[] dToSubV = null, dToSubT = null;
                string why;
                if (bnd.Count != 1 || !MeshDiscCut.IsDiscs(sub, out why)) {
                    var cut = new MeshDiscCut(sub) { FeatureWeight = FeatureWeight };
                    if (!cut.Compute() || cut.CutMesh == null || cut.Components != 1)
                        continue;
                    disc = cut.CutMesh;
                    dToSubV = cut.CutToInputVertex;
                    dToSubT = cut.CutToInputTriangle;
                    if (!MeshDiscCut.IsDiscs(disc, out why))
                        continue;
                }

                // Translation-invariant planar projection (subtract first valid vertex id).
                Vector3d origin = Vector3d.Zero;
                foreach (int v in disc.VertexIndices()) {
                    origin = disc.GetVertex(v);
                    break;
                }
                var uv = new Vector2d[disc.MaxVertexID];
                foreach (int v in disc.VertexIndices()) {
                    Vector3d d = disc.GetVertex(v) - origin;
                    uv[v] = new Vector2d(d.Dot(uAx), d.Dot(vAx));
                }
                UVOverlap ov = UVOverlap.Compute(disc, uv);
                if (ov.InvertedTriangles > 0 && ov.OverlappingPairs == 0) {
                    foreach (int v in disc.VertexIndices())
                        uv[v] = new Vector2d(uv[v].x, -uv[v].y);
                    ov = UVOverlap.Compute(disc, uv);
                }
                if (ov.OverlappingPairs > 0 || ov.InvertedTriangles > 0 || CollapsedTriangles(disc, ov) > 0)
                    continue;

                var dToWorkV = new int[disc.MaxVertexID];
                foreach (int v in disc.VertexIndices())
                    dToWorkV[v] = dToSubV != null ? subToWorkV[dToSubV[v]] : subToWorkV[v];
                var dToWorkT = new int[disc.MaxTriangleID];
                foreach (int t in disc.TriangleIndices())
                    dToWorkT[t] = dToSubT != null ? subToWorkT[dToSubT[t]] : subToWorkT[t];

                ParameterizationDistortion dist = ParameterizationDistortion.Compute(disc, uv);
                bool within = dist.Triangles > 0
                    ? dist.MeanAreaDistortion <= MaxAreaDistortion && dist.MeanConformal <= MaxConformalDistortion
                    : true;
                flatCharts.Add(new Chart {
                    Disc = disc,
                    UV = uv,
                    ToWorkV = dToWorkV,
                    ToWorkT = dToWorkT,
                    Injective = true,
                    Info = new ChartInfo {
                        Triangles = disc.TriangleCount,
                        Method = "flat",
                        Distortion = dist,
                        WithinLimits = within
                    }
                });
                for (int k = 0; k < regTris.Count; ++k)
                    isFlat[regTris[k]] = true;
            }

            if (flatCharts.Count == 0)
                return false;

            // Group remaining non-flat triangles into connected components on work.
            var label = new int[work.MaxTriangleID];
            for (int i = 0; i < label.Length; ++i)
                label[i] = -1;
            var remComps = new List<List<int>>();
            var stack = new Stack<int>();
            foreach (int seed in work.TriangleIndices()) {
                if (isFlat[seed] || label[seed] >= 0)
                    continue;
                var comp = new List<int>();
                stack.Push(seed);
                label[seed] = remComps.Count;
                while (stack.Count > 0) {
                    int t = stack.Pop();
                    comp.Add(t);
                    Index3i nb = work.GetTriNeighbourTris(t);
                    for (int j = 0; j < 3; ++j) {
                        int n = nb[j];
                        if (n != DMesh3.InvalidID && !isFlat[n] && label[n] < 0) {
                            label[n] = remComps.Count;
                            stack.Push(n);
                        }
                    }
                }
                comp.Sort();
                remComps.Add(comp);
            }

            if (flatCharts.Count + remComps.Count > MaxCharts)
                return false;

            charts = new List<Chart>(flatCharts);
            int usedRem = 0;
            for (int ri = 0; ri < remComps.Count; ++ri) {
                int budget = Math.Max(1, MaxCharts - flatCharts.Count - usedRem - (remComps.Count - ri - 1));
                int used;
                if (!flattenCharts(remComps[ri], budget, localFrom, null, totalWorkArea, out used, false))
                    return false;
                usedRem += used;
            }

            if (UseChartMerge && charts.Count > 1)
                charts = mergeCharts(charts, totalWorkArea);
            return true;
        }

        bool runFallbackCandidate(List<List<int>> components, double totalWorkArea)
        {
            resetCandidateState();
            for (int ci = 0; ci < components.Count; ++ci)
                charts.AddRange(unfoldToCharts(components[ci], ref globalUnfoldSteps));
            if (charts.Count == 0)
                return fail(UVAtlasStatus.Failed, "no charts produced by unfold fallback");
            SelectedCandidate = "fallback";
            assemble(totalWorkArea, false, false);
            applyScaleExp();
            return Status == UVAtlasStatus.Success;
        }

        bool runWithTwoMapSelection(List<List<int>> components, int localFrom, double totalWorkArea)
        {
            double[] triArea;
            Vector3d[] triNormal;
            List<FlatRegion> flatRegions;
            List<InteriorWorkEdge> interiorEdges;
            precomputeWorkGeometry(totalWorkArea, out triArea, out triNormal, out flatRegions, out interiorEdges);
            double workDiag = work.GetBounds().Diagonal.Length;

            int positiveAreaComponents = 0;
            for (int ci = 0; ci < components.Count; ++ci) {
                List<int> comp = components[ci];
                double ca = 0.0;
                for (int k = 0; k < comp.Count; ++k)
                    ca += triArea[comp[k]];
                if (ca > 0.0)
                    positiveAreaComponents++;
            }

            // Fast path: pure curved/organic meshes with no flat regions have identical flatMerge and after candidates.
            if (flatRegions.Count == 0 && ForceCandidateFailureForTest == null) {
                resetCandidateState();
                if (!buildStandardCharts(components, localFrom, totalWorkArea))
                    return runFallbackCandidate(components, totalWorkArea);
                SelectedCandidate = "after";
                assemble(totalWorkArea, false, true);
                if (Status == UVAtlasStatus.Failed)
                    return runFallbackCandidate(components, totalWorkArea);
                applyScaleExp();
                return Status == UVAtlasStatus.Success;
            }

            // Candidate 1: standard chart-merge pipeline ("after").
            bool forceFailAfter = ForceCandidateFailureForTest != null && ForceCandidateFailureForTest("after");
            CandidateState afterState = null;
            if (!forceFailAfter) {
                resetCandidateState();
                if (buildStandardCharts(components, localFrom, totalWorkArea)) {
                    assemble(totalWorkArea, false, true);
                    afterState = captureCandidateState("after", false, triArea, triNormal, totalWorkArea, workDiag, flatRegions, interiorEdges);
                }
            }

            // Preserve Auto's clean 1-chart-per-component cone unwrap when every positive-area component succeeded with cones.
            if (Method == Methods.Auto && !forceFailAfter && afterState != null
                && afterState.Metrics.IsSuccess && afterState.ConeComponents > 0
                && afterState.ConeComponents >= positiveAreaComponents) {
                applyCandidateState(afterState);
                applyScaleExp();
                return true;
            }

            // Candidate 2: flat-preserving chart-merge pipeline ("flatMerge").
            bool forceFailFlat = ForceCandidateFailureForTest != null && ForceCandidateFailureForTest("flatMerge");
            CandidateState flatState = null;
            if (!forceFailFlat && flatRegions.Count > 0) {
                resetCandidateState();
                if (buildFlatMergeCharts(localFrom, totalWorkArea, flatRegions)) {
                    assemble(totalWorkArea, false, true);
                    flatState = captureCandidateState("flatMerge", false, triArea, triNormal, totalWorkArea, workDiag, flatRegions, interiorEdges);
                }
            }

            CandidateMetrics fm = flatState != null ? flatState.Metrics : new CandidateMetrics { Usable = false };
            CandidateMetrics am = afterState != null ? afterState.Metrics : new CandidateMetrics { Usable = false };
            int pick = SelectCandidateIndex(in fm, in am);
            if (pick < 0)
                return runFallbackCandidate(components, totalWorkArea);

            applyCandidateState(pick == 0 ? flatState : afterState);
            if (pick == 0 && afterState != null) {
                ConeAttempts = afterState.ConeAttempts;
                AheadUsed = afterState.AheadUsed;
            }
            applyScaleExp();
            return Status == UVAtlasStatus.Success;
        }
    }
}
