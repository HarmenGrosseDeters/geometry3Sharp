// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Threading;
using g3;

namespace gs
{
    public partial class MeshAlphaWrap
    {
        WrapStatus setup()
        {
            EstimatedTriangles = 0; EstimatedRimTriangles = 0;
            AlphaCoarsening = 1;
            UsedAlpha = 0; UsedOffset = 0;
            var tris = new List<Vector3d>();
            var pts = new List<Vector3d>();
            if (Mesh != null) {
                foreach (int tid in Mesh.TriangleIndices()) {
                    Index3i t = Mesh.GetTriangle(tid);
                    tris.Add(Mesh.GetVertex(t.a)); tris.Add(Mesh.GetVertex(t.b)); tris.Add(Mesh.GetVertex(t.c));
                }
                foreach (int vid in Mesh.VertexIndices())
                    if (Mesh.GetVtxEdgeCount(vid) == 0) pts.Add(Mesh.GetVertex(vid));
            }
            if (Points != null)
                pts.AddRange(Points);
            if (tris.Count == 0 && pts.Count == 0) {
                Error = "input has no triangles and no points";
                return WrapStatus.EmptyInput;
            }
            foreach (var list in new[] { tris, pts })
                foreach (Vector3d v in list)
                    if (!MathUtil.IsFinite(v.x) || !MathUtil.IsFinite(v.y) || !MathUtil.IsFinite(v.z)) {
                        Error = "input has non-finite coordinates";
                        return WrapStatus.InvalidInput;
                    }
            // the supported range (class comment, docs/internal/QA.md 2.5a): outside it the wrap ran for minutes (beyond 2^+-180),
            // subnormals break exact 2^k scaling, and clusters far from the origin lose precision (extent < 2^-40 * max)
            string outside = outside_range(tris, pts);
            if (outside != null) {
                Error = outside;
                return WrapStatus.InvalidInput;
            }
            // (a caller that wraps the same mesh again shares the oracle: it depends on the triangles and points alone)
            oracle = Shared == null || Points?.Count > 0 ? new AlphaWrapOracle(tris, pts) : Shared.Oracle(Mesh, () => new AlphaWrapOracle(tris, pts));
            oracle.ForceExactPathForTests = ForceExactOracleForTests;
            oracle.DisableFastEntryBandGuardForTests = DisableFastEntryBandGuardForTests;
            oracle.CountStatsForTests = CountOracleStatsForTests;
            Counts["input_triangles"] = oracle.Triangles;
            Counts["input_segments"] = oracle.Segments;
            Counts["input_points"] = oracle.Points;

            AxisAlignedBox3d bounds = oracle.Bounds;
            diag = bounds.DiagonalLength;
            alpha = Alpha > 0 ? Alpha : (RelativeAlpha > 0 ? diag / RelativeAlpha : 0);
            offset = Offset > 0 ? Offset : (RelativeOffset > 0 ? diag / RelativeOffset : 0);
            // the raw-size budget: from the area of the input triangles, before anything is inserted
            double area = 0;
            for (int i = 0; i + 2 < tris.Count; i += 3)
                area += 0.5 * (tris[i + 1] - tris[i]).Cross(tris[i + 2] - tris[i]).Length;
            // an open input is wrapped on both sides (issue #1113): the area of its open components counts twice. The offset band (issue
            // #1593): where the wrap goes around a rim or a sharp edge at the radius of the offset, and over a sheet at a distance of the
            // offset, it needs triangles of the offset's size, which no density of alpha has. EstimatedTriangles is
            //   EstimateDensity * (area + open area) / alpha^2                                                        (the bulk)
            // + SheetOffsetDensity * sheet area * max(0, alpha / offset - SheetOffsetRatio) / alpha^2                  (flat sheets close to the input)
            // + (RimDensity * (open boundary + rim of the thin components) + SharpDensity * other sharp edges) / offset      (the rims)
            // with the sheet area the open area and half the area of the thin closed components (plates). The analysis costs time in proportion to the
            // input's triangle count (benchmarks/OpenSoupWrapBenchmark), so the wrap itself does not depend on it. A closed solid without sharp edges
            // adds 0.0 for each term: bit for bit the estimate of before.
            // (divided twice: alpha^2 underflows below about 1e-162, and an infinite estimate must still be coarsened)
            AlphaWrapEstimate.EstimateTerms terms = alpha > 0 ? AlphaWrapEstimate.Terms(tris, alpha) : new AlphaWrapEstimate.EstimateTerms();
            double effectiveArea = area + terms.OpenArea;
            double sheetArea = terms.OpenArea + 0.5 * terms.ThinArea;
            // (the ratio alpha / offset, which MaxEstimatedTriangles keeps, at most MaxOffsetRatio: a tiny or subnormal offset makes it infinite, and
            // 0 * infinity is NaN, which silently switches the budget off; a rim and a band need a positive offset)
            double ratio = offset > 0 && alpha > 0 ? Math.Min(alpha / offset, MaxOffsetRatio) : 0;
            double bandArea = sheetArea > 0 ? sheetArea * Math.Max(0.0, ratio - SheetOffsetRatio) * SheetOffsetDensity : 0;
            double rimLength = ratio > 0 ? RimDensity * (terms.OpenBoundary + terms.ThinRim) + SharpDensity * terms.ThickSharp : 0;
            double rim = rimLength > 0 ? rimLength * ratio / alpha : 0;
            EstimatedTriangles = alpha > 0 ? EstimateDensity * effectiveArea / alpha / alpha + bandArea / alpha / alpha + rim : 0;
            EstimatedRimTriangles = alpha > 0 ? bandArea / alpha / alpha + rim : 0;
            if (forcedCoarsening > 0) {
                // (the second pass of TwoPassBudget: the factor is set from the first pass's real count; 1 is the requested alpha and offset untouched)
                AlphaCoarsening = forcedCoarsening;
                if (forcedCoarsening != 1) { alpha *= forcedCoarsening; offset *= forcedCoarsening; }
            } else if (MaxEstimatedTriangles > 0 && EstimatedTriangles > MaxEstimatedTriangles) {
                // the alpha whose estimate is the budget: the bulk and the band go with 1 / alpha^2 and the rims with 1 / alpha (alpha
                // and offset are scaled together), P / k^2 + R / k = budget for the factor k on the requested alpha; without a rim
                // or band term the old sqrt(density * area / budget), bit for bit
                double coarse;
                if (EstimatedRimTriangles > 0) {
                    // (c = alpha * k: c^2 budget - rim alpha c - (density area + band) = 0, without a division by alpha^2)
                    double budget = MaxEstimatedTriangles, rimAlpha = rimLength * ratio, bulkArea = EstimateDensity * effectiveArea + bandArea;
                    coarse = (rimAlpha + Math.Sqrt(rimAlpha * rimAlpha + 4 * budget * bulkArea)) / (2 * budget);
                } else {
                    coarse = Math.Sqrt(EstimateDensity * effectiveArea / MaxEstimatedTriangles);
                }
                double cap = MaxAlphaCoarsening > 0 ? Math.Max(1.0, MaxAlphaCoarsening) : double.PositiveInfinity;
                if (coarse / alpha > cap) {
                    // (limited: the requested alpha times the cap, so the result follows the requested alpha, not only the area)
                    AlphaCoarsening = cap;
                    alpha *= cap;
                    offset *= AlphaCoarsening;
                } else {
                    AlphaCoarsening = coarse / alpha;
                    if (offset > 0) {
                        if (double.IsPositiveInfinity(AlphaCoarsening) &&
                            alpha > 0 && MathUtil.IsFinite(alpha) && MathUtil.IsFinite(offset) &&
                            coarse > 0 && MathUtil.IsFinite(coarse)) {
                            // Round the scaled offset once, even when the intermediate scale exceeds binary64 range.
                            ExactPoint3.Decompose(offset, out var offsetMantissa, out int offsetExponent);
                            ExactPoint3.Decompose(coarse, out var coarseMantissa, out int coarseExponent);
                            ExactPoint3.Decompose(alpha, out var alphaMantissa, out int alphaExponent);
                            offset = ExactPoint3.ToDouble(offsetMantissa * coarseMantissa, alphaMantissa,
                                offsetExponent + coarseExponent - alphaExponent);
                        } else {
                            offset *= AlphaCoarsening;
                        }
                    }
                    alpha = coarse;
                }
            }
            UsedAlpha = alpha; UsedOffset = offset;
            if (!(alpha > 0) || !(offset > 0) || double.IsInfinity(alpha) || double.IsInfinity(offset)) {
                Error = "alpha and offset must be positive (relative values need an input of nonzero size)";
                return WrapStatus.InvalidParameters;
            }
            contact = ContactTolerance * offset;

            // the box keeps the offset surface strictly inside, with room for alpha balls around it
            AxisAlignedBox3d box = bounds;
            double margin = 2 * (offset + alpha) + 1e-3 * Math.Max(diag, offset);
            // (the retry of Compute: a slightly different margin on each side, so the box is not symmetric to the input)
            if (asymmetricBox) {
                box.Min -= margin * new Vector3d(1.0137, 1.0291, 1.0413);
                box.Max += margin * new Vector3d(1.0371, 1.0173, 1.0239);
            } else {
                box.Expand(margin);
            }
            // a margin below the units in the last place of the coordinates is lost (a flat input far from the origin gives
            // a box of no extent), and a box that overflows has corners that are not finite
            if (!(box.Min.IsFinite && box.Max.IsFinite && box.Max.x > box.Min.x && box.Max.y > box.Min.y && box.Max.z > box.Min.z)) {
                Error = "the extent of the input (with the margin of the box) does not fit double coordinates";
                return WrapStatus.InvalidInput;
            }
            dt = new Delaunay3(box);
            // the cell stamps of the new triangulation start again: entries of an earlier Compute() would match
            Array.Clear(centerStamp, 0, centerStamp.Length);
            Array.Clear(touchStamp, 0, touchStamp.Length);
            vertexDistance.Clear();
            reset_near_facets();
            for (int v = 0; v < dt.VertexCount; ++v)
                vertexDistance.Add(double.NaN);
            ensure_labels();
            foreach (int c in dt.CellIndices())
                label[c] = Inside;
            gates.Clear();
            foreach (int c in dt.CellIndices())
                for (int i = 0; i < 4; ++i)
                    if (dt.Neighbour(c, i) < 0) push_gate(c, i);
            return WrapStatus.Success;
        }

        // per cell (valid while the cell's stamp matches): circumcenter, and packed whether-it-touches-input
        // (touchStamp[c] stores 0 if empty, else (stamp << 1) | (touches ? 1 : 0))
        Vector3d[] centerCache = new Vector3d[0];
        int[] centerStamp = new int[0];
        int[] touchStamp = new int[0];

        void ensure_labels()
        {
            if (SkipNearFacets) ensure_nearest_primitives();
            if (label.Length < dt.MaxCellID) {
                int n = Math.Max(dt.MaxCellID, 2 * label.Length);
                Array.Resize(ref label, n);
                Array.Resize(ref centerCache, n); Array.Resize(ref centerStamp, n);
                Array.Resize(ref touchStamp, n);
            }
            // (its own length: the guard can be turned on after a Compute without it)
            if (GuardNarrowPassages && anchor.Length < label.Length) Array.Resize(ref anchor, label.Length);
        }

        Vector3d circumcenter(int c)
        {
            int st = dt.CellStamp(c);
            if (inParallelRound) {
                // negative centerStamp[c] claims the slot exclusively while publishing centerCache[c]
                int cur = Volatile.Read(ref centerStamp[c]);
                if (cur == st) return centerCache[c];
                Vector3d x = dt.Circumcenter(c);
                if (st > 0 && cur >= 0 && Interlocked.CompareExchange(ref centerStamp[c], -st, cur) == cur) {
                    centerCache[c] = x;
                    Volatile.Write(ref centerStamp[c], st);
                }
                return x;
            }
            if (centerStamp[c] != st) {
                centerCache[c] = dt.Circumcenter(c);
                centerStamp[c] = st;
            }
            return centerCache[c];
        }

        byte label_of(int c) { return c < 0 ? Outside : label[c]; }
    }
}
