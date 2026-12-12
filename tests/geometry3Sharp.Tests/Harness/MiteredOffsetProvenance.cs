using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using System.Text;
using g3;
using gs;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Arrangement piece provenance analyzer by primitive-pair type for <see cref="MeshMiteredOffset"/>
    /// (Step 0 of MITERED_OFFSET_STRATEGY.md). Reads the exact arrangement through the read-only
    /// <see cref="MeshMiteredOffset.ArrangementProvenanceHook"/> without altering any library behaviour.
    /// </summary>
    public static class MiteredOffsetProvenance
    {
        public const int KindCount = 6;

        public static readonly string[] KindNames = {
            "WorkMesh",
            "Prism",
            "Wedge",
            "CornerOuter",
            "CornerSlab",
            "OctreeFiller"
        };

        public sealed class ProvenanceReport
        {
            public bool Captured;
            public bool UsedConvexInset;
            public bool UsedSingleMeshOutward;
            public int PrismPolyCount;
            public int WedgePolyCount;
            public int CornerPolyCount;
            public int FillerPolyCount;
            public int CombinedPreCancelTris;
            public int CancelledPairs;
            public int ArrangementInputTris;
            public long TotalPieces;
            public long TotalUnsplitPieces;
            public long TotalSplitPieces;

            /// <summary> Exact pieces hosted on input triangles of each kind; sums identically to <see cref="TotalPieces"/>. </summary>
            public readonly long[] PiecesByHostKind = new long[KindCount];
            /// <summary> Input triangles of each kind entering the exact arrangement (after 2-chain cancellation). </summary>
            public readonly long[] InputTrisByKind = new long[KindCount];
            /// <summary> Unsplit (0-partner) pieces by host kind. </summary>
            public readonly long[] UnsplitPiecesByKind = new long[KindCount];
            /// <summary> Split (>=1 partner) pieces by host kind. </summary>
            public readonly long[] SplitPiecesByHostKind = new long[KindCount];
            /// <summary> Split pieces on triangles whose partners span more than one primitive kind. </summary>
            public readonly long[] MultiPartnerPiecesByHost = new long[KindCount];

            /// <summary> Exact unordered intersecting input-triangle pairs {kA, kB} (kA &lt;= kB), deduplicated across Partners + Coplanar. </summary>
            public readonly long[,] IntersectionPairsByPair = new long[KindCount, KindCount];
            /// <summary> Exact directed arrangement segments (host kA, partner kB). </summary>
            public readonly long[,] SegmentsByDirectedPair = new long[KindCount, KindCount];
            /// <summary> Exact pieces on split triangles whose partners are all of one kind, indexed by unordered {kA, kB} (kA &lt;= kB). </summary>
            public readonly long[,] PurePairPieces = new long[KindCount, KindCount];
            /// <summary>
            /// Deterministic integer piece attribution by unordered pair {kA, kB} (kA &lt;= kB): exact for single-kind-partner
            /// triangles and segment-share largest-remainder distributed for multi-kind-partner triangles. Sums identically to
            /// <see cref="TotalSplitPieces"/>.
            /// </summary>
            public readonly long[,] AttributedPiecesByPair = new long[KindCount, KindCount];

            // Corner polyhedron triangle-count distribution (pre-cancellation).
            public int CornerMinTris;
            public double CornerMeanTris;
            public int CornerMaxTris;
            public long CornerTotalTris;
            public long CornerOverlapSlabTris;
            public CornerClassificationReport CornerClasses;

            public int BooleanPatches;
            public int SimplifyVerticesRemoved;
            public bool SimplifyReverted;
            public int SimplifySelfIntersectionRetries;
            public double TotalMs;
            public double ConstructUnionRoundMs;
            public double CleanupVerifyMs;

            public long PairAttributedPieces(int a, int b)
            {
                int lo = a <= b ? a : b;
                int hi = a <= b ? b : a;
                return AttributedPiecesByPair[lo, hi];
            }

            public long PairIntersections(int a, int b)
            {
                int lo = a <= b ? a : b;
                int hi = a <= b ? b : a;
                return IntersectionPairsByPair[lo, hi];
            }

            public string FormatSummary(string label = null)
            {
                var sb = new StringBuilder();
                if (!string.IsNullOrEmpty(label))
                    sb.AppendLine($"=== Provenance: {label} ===");
                if (!Captured) {
                    sb.AppendLine(UsedConvexInset
                        ? "  UsedConvexInset=true (exact arrangement bypassed, 0 pieces)"
                        : "  No exact arrangement captured.");
                    return sb.ToString();
                }

                sb.AppendLine(string.Format(CultureInfo.InvariantCulture,
                    "  poly=(prism:{0} wedge:{1} corner:{2} filler:{3}) preCancelTris={4} cancPairs={5} arrInTris={6} pieces={7} (unsplit={8} split={9}) patches={10}",
                    PrismPolyCount, WedgePolyCount, CornerPolyCount, FillerPolyCount, CombinedPreCancelTris, CancelledPairs,
                    ArrangementInputTris, TotalPieces, TotalUnsplitPieces, TotalSplitPieces, BooleanPatches));
                if (CornerPolyCount > 0) {
                    sb.AppendLine(string.Format(CultureInfo.InvariantCulture,
                        "  corners: count={0} tris(min={1} mean={2:F1} max={3} total={4}) postCancelSlabTris={5}",
                        CornerPolyCount, CornerMinTris, CornerMeanTris, CornerMaxTris, CornerTotalTris, CornerOverlapSlabTris));
                }

                sb.Append("  hostPieces:");
                for (int k = 0; k < KindCount; ++k) {
                    if (PiecesByHostKind[k] > 0 || InputTrisByKind[k] > 0) {
                        double pct = TotalPieces > 0 ? 100.0 * PiecesByHostKind[k] / TotalPieces : 0.0;
                        sb.Append(string.Format(CultureInfo.InvariantCulture,
                            " {0}={1}({2:F1}%,inT={3})", KindNames[k], PiecesByHostKind[k], pct, InputTrisByKind[k]));
                    }
                }
                sb.AppendLine();

                var pairRows = new List<(int a, int b, long attr, long pure, long pairs)>();
                for (int a = 0; a < KindCount; ++a) {
                    for (int b = a; b < KindCount; ++b) {
                        long attr = AttributedPiecesByPair[a, b];
                        long pairs = IntersectionPairsByPair[a, b];
                        if (attr > 0 || pairs > 0)
                            pairRows.Add((a, b, attr, PurePairPieces[a, b], pairs));
                    }
                }
                pairRows.Sort((x, y) => {
                    int c = y.attr.CompareTo(x.attr);
                    if (c != 0) return c;
                    c = y.pairs.CompareTo(x.pairs);
                    if (c != 0) return c;
                    return x.a != y.a ? x.a.CompareTo(y.a) : x.b.CompareTo(y.b);
                });

                sb.AppendLine("  pairBreakdown (attributed split pieces / pure / exact crossing pairs):");
                foreach (var r in pairRows) {
                    double pct = TotalPieces > 0 ? 100.0 * r.attr / TotalPieces : 0.0;
                    sb.AppendLine(string.Format(CultureInfo.InvariantCulture,
                        "    {0,-24} attr={1,8} ({2,5:F1}%)  pure={3,8}  pairs={4,8}",
                        KindNames[r.a] + "-" + KindNames[r.b], r.attr, pct, r.pure, r.pairs));
                }
                if (CornerClasses != null)
                    sb.Append(CornerClasses.FormatSummary(TotalPieces));
                return sb.ToString();
            }
        }

        /// <summary>
        /// Builds the deterministic <see cref="MetamorphicGapHelpers.SeededSolid"/> corpus mesh and its standard
        /// nightly offset distance for CLI provenance runs.
        /// </summary>
        public static DMesh3 BuildSeededSolid(int seed, out double distance)
        {
            var rng = new Random(seed * 3571 + 19);
            DMesh3 mesh = MetamorphicGapHelpers.SeededSolid(seed, allowSlivers: false);
            double diag = MetamorphicGapHelpers.TriBounds(mesh).DiagonalLength;
            distance = (0.03 + 0.03 * rng.NextDouble()) * diag;
            return mesh;
        }

        /// <summary>
        /// Runs <paramref name="op"/> with <see cref="MeshMiteredOffset.ArrangementProvenanceHook"/> attached and
        /// returns the exact primitive-pair piece provenance report. Restores the previous hook in a finally block.
        /// </summary>
        public static ProvenanceReport ComputeWithProvenance(
            MeshMiteredOffset op,
            out bool computeOk,
            bool disableConvexFastPath = false)
        {
            ProvenanceReport report = null;
            var prevHook = op.ArrangementProvenanceHook;
            bool prevConvex = op.ConvexInsetEnabled;
            if (disableConvexFastPath)
                op.ConvexInsetEnabled = false;

            var sw = System.Diagnostics.Stopwatch.StartNew();
            double postBoolMs = -1.0;
            op.ArrangementProvenanceHook = snap => {
                sw.Stop();
                postBoolMs = sw.Elapsed.TotalMilliseconds;
                report = Analyze(snap);
                report.CornerClasses = MiteredOffsetCornerClassifier.Analyze(
                    op.Mesh, op.Mode, op.Distance, op.MiterLimit, snap, report);
                prevHook?.Invoke(snap);
                sw.Start();
            };
            try {
                computeOk = op.Compute();
            } finally {
                op.ArrangementProvenanceHook = prevHook;
                op.ConvexInsetEnabled = prevConvex;
            }
            sw.Stop();
            double totalMs = sw.Elapsed.TotalMilliseconds;

            if (report == null) {
                report = new ProvenanceReport {
                    Captured = false,
                    UsedConvexInset = op.UsedConvexInset
                };
            }
            report.BooleanPatches = op.BooleanPatches;
            report.SimplifyVerticesRemoved = op.SimplifyVerticesRemoved;
            report.SimplifyReverted = op.SimplifyReverted;
            report.SimplifySelfIntersectionRetries = op.SimplifySelfIntersectionRetries;
            report.TotalMs = totalMs;
            if (postBoolMs >= 0.0) {
                report.ConstructUnionRoundMs = postBoolMs;
                report.CleanupVerifyMs = Math.Max(0.0, totalMs - postBoolMs);
            }
            return report;
        }

        internal static ProvenanceReport Analyze(MeshMiteredOffset.ArrangementProvenanceSnapshot snap)
        {
            var report = new ProvenanceReport {
                Captured = snap?.Boolean?.Arrangement != null,
                UsedSingleMeshOutward = snap?.UsedSingleMeshOutward ?? false,
                PrismPolyCount = snap?.PrismPolyCount ?? 0,
                WedgePolyCount = snap?.WedgePolyCount ?? 0,
                CornerPolyCount = snap?.CornerPolyCount ?? 0,
                FillerPolyCount = snap?.FillerPolyCount ?? 0,
                CombinedPreCancelTris = snap?.CombinedPreCancelTris ?? 0,
                CancelledPairs = snap?.CancelledPairs ?? 0
            };
            if (!report.Captured)
                return report;

            ExactMeshArrangement arr = snap.Boolean.Arrangement;
            int nTris = arr.Triangles.Count;
            report.ArrangementInputTris = nTris;

            if (snap.CornerTriCounts != null && snap.CornerTriCounts.Count > 0) {
                int minT = int.MaxValue, maxT = 0;
                long sumT = 0;
                for (int i = 0; i < snap.CornerTriCounts.Count; ++i) {
                    int c = snap.CornerTriCounts[i];
                    if (c < minT) minT = c;
                    if (c > maxT) maxT = c;
                    sumT += c;
                }
                report.CornerMinTris = minT;
                report.CornerMaxTris = maxT;
                report.CornerTotalTris = sumT;
                report.CornerMeanTris = (double)sumT / snap.CornerTriCounts.Count;
            }

            // Map every arrangement input triangle index -> OffsetPrimitiveKind (0..5).
            var triKinds = new byte[nTris];
            for (int ti = 0; ti < nTris; ++ti) {
                var t = arr.Triangles[ti];
                byte[] table = t.Mesh == 0 ? snap.Mesh0Kinds : snap.Mesh1Kinds;
                byte k = (table != null && t.Tid >= 0 && t.Tid < table.Length) ? table[t.Tid] : (byte)0;
                if (k >= KindCount) k = 0;
                triKinds[ti] = k;
                report.InputTrisByKind[k]++;
                if (k == (byte)MeshMiteredOffset.OffsetPrimitiveKind.CornerOverlapSlab)
                    report.CornerOverlapSlabTris++;
            }

            // Count exact output pieces per arrangement input triangle.
            var pieceCounts = new int[nTris];
            int totalPieces = arr.Output.Count;
            report.TotalPieces = totalPieces;
            for (int i = 0; i < totalPieces; ++i) {
                int src = arr.Output[i].Source;
                if (src >= 0 && src < nTris) {
                    pieceCounts[src]++;
                    report.PiecesByHostKind[triKinds[src]]++;
                }
            }

            var seenPartners = new HashSet<int>();
            var partnerKindWeights = new long[KindCount];
            var partnerKindCounts = new int[KindCount];

            for (int ti = 0; ti < nTris; ++ti) {
                int kHost = triKinds[ti];
                int pcs = pieceCounts[ti];
                var t = arr.Triangles[ti];

                seenPartners.Clear();
                Array.Clear(partnerKindWeights, 0, KindCount);
                Array.Clear(partnerKindCounts, 0, KindCount);

                var partners = t.Partners;
                for (int i = 0; i < partners.Count; ++i) {
                    int ui = partners[i];
                    if (ui >= 0 && ui < nTris && ui != ti && seenPartners.Add(ui)) {
                        int kP = triKinds[ui];
                        partnerKindCounts[kP]++;
                        if (ti < ui) {
                            int lo = kHost <= kP ? kHost : kP;
                            int hi = kHost <= kP ? kP : kHost;
                            report.IntersectionPairsByPair[lo, hi]++;
                        }
                    }
                }

                // Coplanar neighbors (including meets_only_at_shared) contribute to pair counts only;
                // coplanar edges that actually clip this triangle are weighted via t.Segments below
                // (s.Line = 4 * ui + 1 + k) so non-splitting coplanar neighbors never skew weights.
                var coplanar = t.Coplanar;
                for (int i = 0; i < coplanar.Count; ++i) {
                    int ui = coplanar[i];
                    if (ui >= 0 && ui < nTris && ui != ti && seenPartners.Add(ui)) {
                        int kP = triKinds[ui];
                        partnerKindCounts[kP]++;
                        if (ti < ui) {
                            int lo = kHost <= kP ? kHost : kP;
                            int hi = kHost <= kP ? kP : kHost;
                            report.IntersectionPairsByPair[lo, hi]++;
                        }
                    }
                }

                var segs = t.Segments;
                for (int i = 0; i < segs.Count; ++i) {
                    int ui = segs[i].Line >> 2;
                    if (ui >= 0 && ui < nTris && ui != ti) {
                        int kP = triKinds[ui];
                        report.SegmentsByDirectedPair[kHost, kP]++;
                        partnerKindWeights[kP]++;
                    }
                }

                if (pcs == 0)
                    continue;

                // Match ExactMeshArrangement.triangulate_triangle: a triangle is unsplit iff it has no
                // intersection segments and no interior point intersections (meets_only_at_shared coplanar
                // neighbors leave segs and Points empty and emit pcs == 1).
                if (segs.Count == 0 && t.Points.Count == 0) {
                    report.UnsplitPiecesByKind[kHost] += pcs;
                    report.TotalUnsplitPieces += pcs;
                    continue;
                }

                report.SplitPiecesByHostKind[kHost] += pcs;
                report.TotalSplitPieces += pcs;

                // Determine active partner kinds (prefer segment+coplanar weights; fall back to partner counts).
                long weightSum = 0;
                int activeKinds = 0;
                int singleKind = -1;
                for (int k = 0; k < KindCount; ++k) {
                    long w = partnerKindWeights[k];
                    if (w > 0) {
                        weightSum += w;
                        activeKinds++;
                        singleKind = k;
                    }
                }
                if (weightSum == 0) {
                    for (int k = 0; k < KindCount; ++k) {
                        int c = partnerKindCounts[k];
                        if (c > 0) {
                            partnerKindWeights[k] = c;
                            weightSum += c;
                            activeKinds++;
                            singleKind = k;
                        }
                    }
                }

                if (activeKinds == 1 && singleKind >= 0) {
                    int lo = kHost <= singleKind ? kHost : singleKind;
                    int hi = kHost <= singleKind ? singleKind : kHost;
                    report.PurePairPieces[lo, hi] += pcs;
                    report.AttributedPiecesByPair[lo, hi] += pcs;
                } else if (weightSum > 0) {
                    report.MultiPartnerPiecesByHost[kHost] += pcs;
                    // Deterministic largest-remainder integer distribution so AttributedPiecesByPair sums identically to TotalSplitPieces.
                    long allocated = 0;
                    var floors = new long[KindCount];
                    var rems = new long[KindCount];
                    for (int k = 0; k < KindCount; ++k) {
                        if (partnerKindWeights[k] == 0) continue;
                        long num = pcs * partnerKindWeights[k];
                        floors[k] = num / weightSum;
                        rems[k] = num % weightSum;
                        allocated += floors[k];
                    }
                    long leftover = pcs - allocated;
                    while (leftover > 0) {
                        int bestK = -1;
                        long bestRem = -1;
                        for (int k = 0; k < KindCount; ++k) {
                            if (partnerKindWeights[k] > 0 && rems[k] > bestRem) {
                                bestRem = rems[k];
                                bestK = k;
                            }
                        }
                        if (bestK < 0) break;
                        floors[bestK]++;
                        rems[bestK] = -1;
                        leftover--;
                    }
                    for (int k = 0; k < KindCount; ++k) {
                        if (floors[k] == 0) continue;
                        int lo = kHost <= k ? kHost : k;
                        int hi = kHost <= k ? k : kHost;
                        report.AttributedPiecesByPair[lo, hi] += floors[k];
                    }
                } else {
                    // Split solely by self-vertices/points with no partner kind recorded (attribute to self-kind).
                    report.PurePairPieces[kHost, kHost] += pcs;
                    report.AttributedPiecesByPair[kHost, kHost] += pcs;
                }
            }

            return report;
        }
    }
}
