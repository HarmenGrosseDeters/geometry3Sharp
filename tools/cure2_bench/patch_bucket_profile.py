#!/usr/bin/env python3
"""Minimal, gated per-triangle index-bucket profiler for ExactMeshArrangement.cs.

Activated solely when env var G3_PROFILE_BUCKETS=1.
Zero behavior change: records read-only per-triangle timings (Stopwatch.GetTimestamp)
for prepare_triangle, predicted_pieces, and triangulate, plus Segments.Count and
touched flag captured BEFORE ReleaseTouchTables(). Emits [BUCKET] lines after
total.Lap("triangulation") for arrangements with Triangles.Count >= 1000:
  - 16 uniform index buckets
  - cure1's exact 4-thread guided chunks (chunks 0..5 + aggregated rest)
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
        raise SystemExit("Usage: patch_bucket_profile.py <path-to-ExactMeshArrangement.cs>")
    p = Path(sys.argv[1])
    raw = p.read_bytes()
    crlf = b"\r\n" in raw
    s = raw.decode("utf-8").replace("\r\n", "\n")

    # 1. Add gated static flag + instance profiling array fields.
    old_field = "        internal bool ReleaseTouchAfterTriangulation;"
    new_field = """        static readonly bool ProfileBuckets = Environment.GetEnvironmentVariable("G3_PROFILE_BUCKETS") == "1";
        long[] profCrossTicks, profPredTicks, profTriTicks;
        int[] profSegs, profPieces;
        byte[] profTouched;
        internal bool ReleaseTouchAfterTriangulation;"""
    s = replace_once(s, old_field, new_field, "ProfileBuckets fields")

    # 2. Instrument prepare_triangle loop.
    old_prep = """                int before = PointCount;
                gParallel.ForRange(Triangles.Count, () => new PrepareScratch(this), (ti, scratch) => {
                    if (Cancellation.IsCancellationRequested == false)
                        prepare_triangle(ti, scratch);
                });"""
    new_prep = """                int before = PointCount;
                int profN = Triangles.Count;
                bool doProf = ProfileBuckets && profN >= 1000;
                if (doProf) {
                    profCrossTicks = new long[profN];
                    profPredTicks = new long[profN];
                    profTriTicks = new long[profN];
                    profSegs = new int[profN];
                    profPieces = new int[profN];
                    profTouched = new byte[profN];
                } else {
                    profCrossTicks = null; profPredTicks = null; profTriTicks = null;
                    profSegs = null; profPieces = null; profTouched = null;
                }
                gParallel.ForRange(Triangles.Count, () => new PrepareScratch(this), (ti, scratch) => {
                    if (Cancellation.IsCancellationRequested == false) {
                        if (doProf) {
                            long t0 = System.Diagnostics.Stopwatch.GetTimestamp();
                            prepare_triangle(ti, scratch);
                            profCrossTicks[ti] = System.Diagnostics.Stopwatch.GetTimestamp() - t0;
                        } else {
                            prepare_triangle(ti, scratch);
                        }
                    }
                });"""
    s = replace_once(s, old_prep, new_prep, "prepare_triangle loop")

    # 3. Instrument predict_pieces loop.
    old_pred = """            gParallel.ForRange(Triangles.Count, (ti) => {
                if (Cancellation.IsCancellationRequested == false)
                    per[ti] = predicted_pieces(ti);
            });"""
    new_pred = """            long[] pTicks = profPredTicks;
            gParallel.ForRange(Triangles.Count, (ti) => {
                if (Cancellation.IsCancellationRequested == false) {
                    if (pTicks != null) {
                        long t0 = System.Diagnostics.Stopwatch.GetTimestamp();
                        per[ti] = predicted_pieces(ti);
                        pTicks[ti] = System.Diagnostics.Stopwatch.GetTimestamp() - t0;
                    } else {
                        per[ti] = predicted_pieces(ti);
                    }
                }
            });"""
    s = replace_once(s, old_pred, new_pred, "predict_pieces loop")

    # 4. Instrument triangulate loop & capture Segments.Count + touched flag BEFORE ReleaseTouchTables().
    old_tri = """                gParallel.ForRange(Triangles.Count, () => new TriangulateScratch(this), (ti, scratch) => {
                    if (Cancellation.IsCancellationRequested == false && triangulated(Triangles[ti]))
                        triangulate(ti, scratch, out pieces[ti], out constraints[ti]);
                });
                touchedPoints = null;
                if (ReleaseTouchAfterTriangulation)
                    ReleaseTouchTables();"""
    new_tri = """                gParallel.ForRange(Triangles.Count, () => new TriangulateScratch(this), (ti, scratch) => {
                    if (doProf) {
                        var tch = triTouch != null ? triTouch[ti] : null;
                        int segC = (tch != null && tch.Segments != null) ? tch.Segments.Count : 0;
                        bool isT = tch != null && (segC > 0 || (tch.Points != null && tch.Points.Count > 0) || (tch.Coplanar != null && tch.Coplanar.Count > 0));
                        profSegs[ti] = segC;
                        profTouched[ti] = isT ? (byte)1 : (byte)0;
                    }
                    if (Cancellation.IsCancellationRequested == false && triangulated(Triangles[ti])) {
                        if (doProf) {
                            long t0 = System.Diagnostics.Stopwatch.GetTimestamp();
                            triangulate(ti, scratch, out pieces[ti], out constraints[ti]);
                            profTriTicks[ti] = System.Diagnostics.Stopwatch.GetTimestamp() - t0;
                        } else {
                            triangulate(ti, scratch, out pieces[ti], out constraints[ti]);
                        }
                    }
                });
                touchedPoints = null;
                if (ReleaseTouchAfterTriangulation)
                    ReleaseTouchTables();"""
    s = replace_once(s, old_tri, new_tri, "triangulate loop")

    # 5. Emit [BUCKET] summary, 16 uniform buckets, and exact cure1 4-thread guided chunks after total.Lap("triangulation").
    old_lap = """                total.Lap("triangulation");
            } finally {"""
    new_lap = """                total.Lap("triangulation");
                if (doProf) {
                    emit_bucket_profile(pieces);
                }
            } finally {
                profCrossTicks = null; profPredTicks = null; profTriTicks = null;
                profSegs = null; profPieces = null; profTouched = null;"""
    s = replace_once(s, old_lap, new_lap, "emit bucket profile")

    # 6. Add emit_bucket_profile helper right after ReleaseTouchTables().
    old_helper_anchor = """        internal bool ReleaseTouchAfterTriangulation;"""
    helper_code = """        void emit_bucket_profile(List<OutputTriangle>[] pieces)
        {
            int n = Triangles.Count;
            double freqMs = 1000.0 / System.Diagnostics.Stopwatch.Frequency;
            var inv = System.Globalization.CultureInfo.InvariantCulture;
            long totTouched = 0, totSegs = 0, totPieces = 0;
            long totCross = 0, totPred = 0, totTri = 0;
            int maxTi = -1; long maxTriTicks = -1;
            int maxSegTi = -1; int maxSegs = -1;
            for (int ti = 0; ti < n; ++ti) {
                InputTriangle t = Triangles[ti];
                int pc = (is_culled(ti) || triangulated(t) == false) ? 0
                    : (pieces[ti] != null ? pieces[ti].Count : (t.Degenerate ? 0 : 1));
                profPieces[ti] = pc;
                totTouched += profTouched[ti];
                totSegs += profSegs[ti];
                totPieces += pc;
                totCross += profCrossTicks[ti];
                totPred += profPredTicks[ti];
                totTri += profTriTicks[ti];
                if (profTriTicks[ti] > maxTriTicks) { maxTriTicks = profTriTicks[ti]; maxTi = ti; }
                if (profSegs[ti] > maxSegs) { maxSegs = profSegs[ti]; maxSegTi = ti; }
            }
            double totTriMs = totTri * freqMs;
            Console.WriteLine(string.Format(inv,
                "[BUCKET] summary tris={0} touched={1} segs={2} pieces={3} cross_ms={4:F1} pred_ms={5:F1} tri_ms={6:F1} max_tri_ti={7} max_tri_ms={8:F1} max_tri_segs={9} max_seg_ti={10} max_segs={11} max_seg_tri_ms={12:F1}",
                n, totTouched, totSegs, totPieces, totCross * freqMs, totPred * freqMs, totTriMs,
                maxTi, maxTriTicks * freqMs, (maxTi >= 0 ? profSegs[maxTi] : 0),
                maxSegTi, maxSegs, (maxSegTi >= 0 ? profTriTicks[maxSegTi] * freqMs : 0.0)));
            const int B = 16;
            for (int b = 0; b < B; ++b) {
                int lo = (int)((long)b * n / B);
                int hi = (int)((long)(b + 1) * n / B);
                long tb = 0, sb = 0, pb = 0, cb = 0, prb = 0, trb = 0;
                for (int ti = lo; ti < hi; ++ti) {
                    tb += profTouched[ti]; sb += profSegs[ti]; pb += profPieces[ti];
                    cb += profCrossTicks[ti]; prb += profPredTicks[ti]; trb += profTriTicks[ti];
                }
                Console.WriteLine(string.Format(inv,
                    "[BUCKET] u b={0} ti={1}..{2} tris={3} touched={4} segs={5} pieces={6} cross_ms={7:F1} pred_ms={8:F1} tri_ms={9:F1} tri_pct={10:F1}%",
                    b, lo, hi - 1, hi - lo, tb, sb, pb, cb * freqMs, prb * freqMs, trb * freqMs,
                    totTriMs > 0 ? (trb * freqMs) / totTriMs * 100.0 : 0.0));
            }
            // Exact cure1 4-thread guided chunks: parts=4, minChunk=max(1,min(4096,n/(64*4))), take=min(rest,max(minChunk,rest/8))
            int parts = 4;
            int minChunk = Math.Max(1, Math.Min(4096, n / (64 * parts)));
            int next = 0, cIdx = 0;
            long restT = 0, restS = 0, restP = 0, restC = 0, restPr = 0, restTr = 0;
            int restLo = -1, restTris = 0, restCount = 0;
            while (next < n) {
                int rest = n - next;
                int take = Math.Min(rest, Math.Max(minChunk, rest / (2 * parts)));
                int lo = next, hi = next + take;
                long tb = 0, sb = 0, pb = 0, cb = 0, prb = 0, trb = 0;
                for (int ti = lo; ti < hi; ++ti) {
                    tb += profTouched[ti]; sb += profSegs[ti]; pb += profPieces[ti];
                    cb += profCrossTicks[ti]; prb += profPredTicks[ti]; trb += profTriTicks[ti];
                }
                if (cIdx < 6) {
                    Console.WriteLine(string.Format(inv,
                        "[BUCKET] g c={0} ti={1}..{2} tris={3} touched={4} segs={5} pieces={6} cross_ms={7:F1} pred_ms={8:F1} tri_ms={9:F1} tri_pct={10:F1}%",
                        cIdx, lo, hi - 1, hi - lo, tb, sb, pb, cb * freqMs, prb * freqMs, trb * freqMs,
                        totTriMs > 0 ? (trb * freqMs) / totTriMs * 100.0 : 0.0));
                } else {
                    if (restLo < 0) restLo = lo;
                    restTris += hi - lo; restCount++;
                    restT += tb; restS += sb; restP += pb;
                    restC += cb; restPr += prb; restTr += trb;
                }
                next = hi;
                cIdx++;
            }
            if (restCount > 0) {
                Console.WriteLine(string.Format(inv,
                    "[BUCKET] g c=rest({0}) ti={1}..{2} tris={3} touched={4} segs={5} pieces={6} cross_ms={7:F1} pred_ms={8:F1} tri_ms={9:F1} tri_pct={10:F1}%",
                    restCount, restLo, n - 1, restTris, restT, restS, restP, restC * freqMs, restPr * freqMs, restTr * freqMs,
                    totTriMs > 0 ? (restTr * freqMs) / totTriMs * 100.0 : 0.0));
            }
        }

        internal bool ReleaseTouchAfterTriangulation;"""
    s = replace_once(s, old_helper_anchor, helper_code, "emit_bucket_profile helper")

    out = s.replace("\n", "\r\n").encode("utf-8") if crlf else s.encode("utf-8")
    p.write_bytes(out)
    sha = hashlib.sha256(Path(__file__).read_bytes()).hexdigest()[:16]
    print(f"Patched {p.name} OK (bucket_patch_sha256={sha})")


if __name__ == "__main__":
    main()
