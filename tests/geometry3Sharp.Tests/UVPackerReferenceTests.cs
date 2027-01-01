using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Differential tests for UVPacker (skyline) and UVOutlinePacker (grid bitmask) against plain reference
    /// implementations (no skyline row skipping, no early abort, no rowRun/NextRun/rowFreeX, no seen-outline resume),
    /// plus a non-threaded reverse-order test for the UVPacker.packBest / skylineFast one-ULP tie fix.
    /// </summary>
    public class UVPackerReferenceTests
    {
        static DMesh3 RectMesh(double[] w, double[] h)
        {
            var m = new DMesh3();
            m.EnableVertexUVs(Vector2f.Zero);
            double ox = 0;
            for (int i = 0; i < w.Length; ++i) {
                double wi = w[i], hi = h[i];
                int v0 = m.AppendVertex(new Vector3d(ox, 0, 0));
                int v1 = m.AppendVertex(new Vector3d(ox + wi, 0, 0));
                int v2 = m.AppendVertex(new Vector3d(ox + wi, hi, 0));
                int v3 = m.AppendVertex(new Vector3d(ox, hi, 0));
                m.SetVertexUV(v0, new Vector2f(0, 0));
                m.SetVertexUV(v1, new Vector2f((float)wi, 0));
                m.SetVertexUV(v2, new Vector2f((float)wi, (float)hi));
                m.SetVertexUV(v3, new Vector2f(0, (float)hi));
                m.AppendTriangle(v0, v1, v2);
                m.AppendTriangle(v0, v2, v3);
                ox += wi + 1.0;
            }
            return m;
        }

        static Vector2d[] RectUVs(double[] w, double[] h)
        {
            var uv = new Vector2d[4 * w.Length];
            for (int i = 0; i < w.Length; ++i) {
                uv[4 * i] = new Vector2d(0, 0);
                uv[4 * i + 1] = new Vector2d(w[i], 0);
                uv[4 * i + 2] = new Vector2d(w[i], h[i]);
                uv[4 * i + 3] = new Vector2d(0, h[i]);
            }
            return uv;
        }

        static void GenerateRects(Random rng, int n, int mode, out double[] w, out double[] h)
        {
            w = new double[n];
            h = new double[n];
            for (int i = 0; i < n; ++i) {
                double a, b;
                if (mode == 0) {
                    a = 0.05 + rng.NextDouble() * 4.0;
                    b = 0.05 + rng.NextDouble() * 4.0;
                } else if (mode == 1) {
                    a = 0.1 * (1 + rng.Next(1, 20));
                    b = 0.1 * (1 + rng.Next(1, 20));
                } else {
                    a = (1 + rng.Next(1, 15)) / 3.0;
                    b = (1 + rng.Next(1, 15)) / 3.0;
                }
                // Keep w >= h so axis-aligned rectangles keep their orientation under ContMinBox2.
                w[i] = Math.Max(a, b);
                h[i] = Math.Min(a, b);
            }
        }

        // ---- Point 3: non-threaded reverse-order race test for UVPacker.packBest / skylineFast ----

        [Fact]
        public void UVPacker_ChooseBestWidth_ReverseOrderMatchesSerial_OnOneUlpTie()
        {
            // Two rectangles with pad = 0.5 and AllowRotation = false:
            //   W0 = 2.0 (side-by-side): span0 = 0.75 + (0.75 + 2^-52) = 1.5 + 2^-52, side0 = span0 + 0.5 = 2.0 (round-to-even).
            //   W1 = 1.0 (stacked):      span1 = 0.75 + 0.75 = 1.5,                  side1 = span1 + 0.5 = 2.0.
            // Thus span1 < span0 by 1 ULP while span0 + pad == span1 + pad == 2.0.
            // In serial order [W0, W1], W0 wins because side1 is not strictly < side0.
            // In reverse order [W1, W0], W1 sets known = 1.5 first; W0 must NOT be abandoned since usedW + pad == known + pad.
            const double pad = 0.5;
            double ulp = Math.Pow(2.0, -52);
            double[] w = { 0.25, 0.25 + ulp };
            double[] h = { 0.25, 0.25 };
            double span0 = (w[0] + pad) + (w[1] + pad);
            double span1 = (h[0] + pad) + (h[1] + pad);
            Assert.True(span1 < span0);
            Assert.Equal(BitConverter.DoubleToInt64Bits(span0 + pad), BitConverter.DoubleToInt64Bits(span1 + pad));

            var packer = new UVPacker(RectMesh(w, h)) { AllowRotation = false };
            double[] ws = { 2.0, 1.0 };
            double serialSide, reverseSide;
            double serialW = packer.chooseBestWidth(w, h, ws, pad, ws[0], parallel: false, reverseOrder: false, out serialSide);
            double reverseW = packer.chooseBestWidth(w, h, ws, pad, ws[0], parallel: false, reverseOrder: true, out reverseSide);

            Assert.Equal(2.0, serialW);
            Assert.Equal(serialW, reverseW);
            Assert.Equal(BitConverter.DoubleToInt64Bits(serialSide), BitConverter.DoubleToInt64Bits(reverseSide));
        }

        // ---- Point 4a: plain skyline reference (no row skipping, no early abort) vs UVPacker ----

        struct PlainSeg { public double X, Y, W; }

        static double PlainSkyline(double[] cw, double[] ch, double W, double pad, bool allowRotation, double[] outX, double[] outY, bool[] outRot)
        {
            var sky = new List<PlainSeg> { new PlainSeg { X = 0, Y = 0, W = W } };
            double height = 0, usedW = 0, eps = 1e-12 * W, WM = W * (1 + 1e-12);
            int rots = allowRotation ? 2 : 1;
            for (int q = 0; q < cw.Length; ++q) {
                double bestTop = double.PositiveInfinity, bestX = 0, bestY = 0;
                int bestI = -1;
                bool bestRot = false;
                for (int rot = 0; rot < rots; ++rot) {
                    double rw = (rot == 0 ? cw[q] : ch[q]) + pad;
                    double rh = (rot == 0 ? ch[q] : cw[q]) + pad;
                    for (int i = 0; i < sky.Count; ++i) {
                        double x = sky[i].X;
                        if (x + rw > WM) break;
                        // Plain search: no sky[i].Y + rh > bestTop + eps skip.
                        double y = 0, end = x + rw - eps;
                        for (int j = i; j < sky.Count && sky[j].X < end; ++j)
                            y = Math.Max(y, sky[j].Y);
                        double top = y + rh;
                        if (top < bestTop - eps || (Math.Abs(top - bestTop) <= eps && x < bestX)) {
                            bestTop = top; bestX = x; bestY = y; bestI = i; bestRot = rot == 1;
                        }
                    }
                }
                if (bestI < 0)
                    return double.PositiveInfinity;
                double w = (bestRot ? ch[q] : cw[q]) + pad;
                if (outX != null) { outX[q] = bestX; outY[q] = bestY; outRot[q] = bestRot; }
                height = Math.Max(height, bestTop);
                usedW = Math.Max(usedW, bestX + w);
                // Plain search: no early abort on known.

                double x0 = bestX, x1 = bestX + w;
                var next = new List<PlainSeg>(sky.Count + 2);
                bool ins = false;
                for (int i = 0; i < sky.Count; ++i) {
                    PlainSeg s = sky[i];
                    double a = s.X, b = s.X + s.W;
                    if (b <= x0 || a >= x1) {
                        if (a >= x1 && !ins) { next.Add(new PlainSeg { X = x0, Y = bestTop, W = w }); ins = true; }
                        next.Add(s);
                        continue;
                    }
                    if (a < x0) next.Add(new PlainSeg { X = a, Y = s.Y, W = x0 - a });
                    if (!ins) { next.Add(new PlainSeg { X = x0, Y = bestTop, W = w }); ins = true; }
                    if (b > x1) next.Add(new PlainSeg { X = x1, Y = s.Y, W = b - x1 });
                }
                if (!ins) next.Add(new PlainSeg { X = x0, Y = bestTop, W = w });
                sky.Clear();
                for (int i = 0; i < next.Count; ++i) {
                    if (next[i].W <= 0) continue;
                    PlainSeg s = next[i];
                    if (sky.Count > 0 && sky[sky.Count - 1].Y == s.Y) {
                        PlainSeg l = sky[sky.Count - 1];
                        l.W = s.X + s.W - l.X;
                        sky[sky.Count - 1] = l;
                    } else {
                        sky.Add(s);
                    }
                }
            }
            return Math.Max(height, usedW);
        }

        static double PlainPackBest(double[] w, double[] h, double pad, int grid, bool allowRotation, out double chosenW)
        {
            var idx = Enumerable.Range(0, w.Length)
                .OrderByDescending(i => Math.Max(w[i], h[i]) + pad)
                .ThenByDescending(i => Math.Min(w[i], h[i]))
                .ToArray();
            int n = idx.Length;
            var cw = new double[n];
            var ch = new double[n];
            double area = 0, minW = 0;
            for (int i = 0; i < n; ++i) {
                cw[i] = w[idx[i]];
                ch[i] = h[idx[i]];
                area += (cw[i] + pad) * (ch[i] + pad);
                minW = Math.Max(minW, (allowRotation ? Math.Min(cw[i], ch[i]) : cw[i]) + pad);
            }
            const int steps = 24;
            double s0 = Math.Max(Math.Sqrt(area), minW);
            var ws = new List<double>();
            for (int k = 0; k <= steps; ++k)
                ws.Add(s0 * (1 + 1.0 * k / steps));
            if (grid > 1) {
                int cols = Math.Min(grid, n);
                double gridWMax = 0;
                for (int i = 0; i < cols; ++i)
                    gridWMax += Math.Max(cw[i], ch[i]) + pad;
                ws.Add(gridWMax);
                var widths = new double[n];
                for (int i = 0; i < n; ++i)
                    widths[i] = (allowRotation ? Math.Min(cw[i], ch[i]) : cw[i]) + pad;
                Array.Sort(widths);
                double gridWMin = 0;
                for (int i = n - cols; i < n; ++i)
                    gridWMin += widths[i];
                if (gridWMin > 0 && gridWMin < gridWMax)
                    ws.Add(gridWMin);
            }
            double bestSide = double.PositiveInfinity;
            chosenW = s0;
            for (int k = 0; k < ws.Count; ++k) {
                double span = PlainSkyline(cw, ch, ws[k], pad, allowRotation, null, null, null);
                double side = span + pad;
                if (side < bestSide) { bestSide = side; chosenW = ws[k]; }
            }
            return bestSide;
        }

        [Fact]
        public void UVPacker_MatchesPlainSkylineReference_300SeededCases()
        {
            double[] paddings = { 0.0, 1.0 / 256.0, 1.0 / 64.0, 0.01, 0.001 };
            var rng = new Random(481701);
            for (int tc = 0; tc < 300; ++tc) {
                int n = 5 + rng.Next(296); // 5..300 rectangles
                int mode = tc % 3;
                double reqPad = paddings[tc % paddings.Length];
                bool allowRot = (tc % 4) != 3;
                double[] w, h;
                GenerateRects(rng, n, mode, out w, out h);

                // Run real UVPacker (both parallel and serial via default Serial = false, no surface scaling so exact w,h).
                DMesh3 m = RectMesh(w, h);
                Vector2d[] uv = RectUVs(w, h);
                var packer = new UVPacker(m) { UV = uv, Padding = reqPad, ScaleChartsToSurfaceArea = false, AllowRotation = allowRot };
                ParameterizationResult r = packer.Compute();
                Assert.True(r.Succeeded, $"case {tc}: {r.Error}");

                // Compare chooseBestWidth (UVPacker's actual packBest/skylineFast path) against plain skyline reference
                // at the exact chart-unit pad UVPacker solved for (plus a second pad when reqPad == 0).
                int grid = reqPad == 0 ? 1 : (int)Math.Ceiling(Math.Sqrt(n));
                double chartPad = reqPad == 0 ? 0.0 : packer.AchievedPadding * Math.Sqrt(w.Zip(h, (a, b) => a * b).Sum() / packer.Coverage);

                // Order charts identically to UVPacker.packBest and build exact candidate width list.
                var idx = Enumerable.Range(0, n)
                    .OrderByDescending(i => Math.Max(w[i], h[i]) + chartPad)
                    .ThenByDescending(i => Math.Min(w[i], h[i]))
                    .ToArray();
                var cw = new double[n];
                var ch = new double[n];
                double area = 0, minW = 0;
                for (int i = 0; i < n; ++i) {
                    cw[i] = w[idx[i]]; ch[i] = h[idx[i]];
                    area += (cw[i] + chartPad) * (ch[i] + chartPad);
                    minW = Math.Max(minW, (allowRot ? Math.Min(cw[i], ch[i]) : cw[i]) + chartPad);
                }
                double s0 = Math.Max(Math.Sqrt(area), minW);
                var ws = new List<double>();
                for (int k = 0; k <= 24; ++k) ws.Add(s0 * (1 + 1.0 * k / 24));
                if (grid > 1) {
                    int cols = Math.Min(grid, n);
                    double gridWMax = 0;
                    for (int i = 0; i < cols; ++i) gridWMax += Math.Max(cw[i], ch[i]) + chartPad;
                    ws.Add(gridWMax);
                    var widths = new double[n];
                    for (int i = 0; i < n; ++i) widths[i] = (allowRot ? Math.Min(cw[i], ch[i]) : cw[i]) + chartPad;
                    Array.Sort(widths);
                    double gridWMin = 0;
                    for (int i = n - cols; i < n; ++i) gridWMin += widths[i];
                    if (gridWMin > 0 && gridWMin < gridWMax) ws.Add(gridWMin);
                }

                double plainW;
                double plainSide = PlainPackBest(w, h, chartPad, grid, allowRot, out plainW);
                double fastSide;
                double fastW = packer.chooseBestWidth(cw, ch, ws, chartPad, s0, parallel: n > 64, reverseOrder: false, out fastSide);
                Assert.True(BitConverter.DoubleToInt64Bits(plainSide) == BitConverter.DoubleToInt64Bits(fastSide),
                    $"case {tc} (n={n}, mode={mode}, pad={reqPad}): plainSide={plainSide:R} fastSide={fastSide:R}");
                Assert.True(BitConverter.DoubleToInt64Bits(plainW) == BitConverter.DoubleToInt64Bits(fastW),
                    $"case {tc} (n={n}, mode={mode}, pad={reqPad}): plainW={plainW:R} fastW={fastW:R}");

                // Also verify placed UV coordinates of UVPacker.Compute() match PlainSkyline at the solved scale bit-for-bit
                // when reqPad == 0 (single packBest pass, no fixed-point iteration drift).
                if (reqPad == 0.0) {
                    var px = new double[n];
                    var py = new double[n];
                    var prot = new bool[n];
                    PlainSkyline(cw, ch, plainW, 0.0, allowRot, px, py, prot);
                    double scale = 1.0 / plainSide;
                    for (int i = 0; i < n; ++i) {
                        int ci = idx[i];
                        double minX = double.PositiveInfinity, minY = double.PositiveInfinity;
                        for (int k = 0; k < 4; ++k) {
                            Vector2d q = r.UV[4 * ci + k];
                            if (q.x < minX) minX = q.x;
                            if (q.y < minY) minY = q.y;
                        }
                        Assert.Equal(BitConverter.DoubleToInt64Bits(px[i] * scale), BitConverter.DoubleToInt64Bits(minX));
                        Assert.Equal(BitConverter.DoubleToInt64Bits(py[i] * scale), BitConverter.DoubleToInt64Bits(minY));
                    }
                }
            }
        }

        // ---- Point 4b: plain outline reference (no rowRun, no NextRun, no rowFreeX, no seen resume) vs UVOutlinePacker ----

        struct PlainRect
        {
            public int Index, MinTid;
            public double W, H, BoxArea;
        }

        static List<Index2i> PlainDilateOffsets(double padCellsF)
        {
            var offs = new List<Index2i>();
            int r = (int)Math.Ceiling(padCellsF) + 1;
            double r2 = padCellsF * padCellsF;
            for (int dy = -r; dy <= r; ++dy) {
                int ay = dy < 0 ? -dy : dy;
                double my = ay > 1 ? ay - 1 : 0;
                for (int dx = -r; dx <= r; ++dx) {
                    int ax = dx < 0 ? -dx : dx;
                    double mx = ax > 1 ? ax - 1 : 0;
                    if ((dx == 0 && dy == 0) || mx * mx + my * my < r2)
                        offs.Add(new Index2i(dx, dy));
                }
            }
            return offs;
        }

        static ulong[] MakeSolidMask(int w, int h, out int wpr)
        {
            wpr = (w + 63) >> 6;
            var data = new ulong[h * wpr];
            int fullWords = w >> 6;
            int rem = w & 63;
            ulong remMask = rem == 0 ? 0UL : (1UL << rem) - 1UL;
            for (int y = 0; y < h; ++y) {
                int rb = y * wpr;
                for (int wi = 0; wi < fullWords; ++wi) data[rb + wi] = ~0UL;
                if (rem > 0) data[rb + fullWords] = remMask;
            }
            return data;
        }

        static bool PlainCanPlace(ulong[] atlas, int atlasWords, ulong[] mask, int mw, int mh, int wpr, int ox, int oy)
        {
            int shift = ox & 63;
            int wOff = ox >> 6;
            if (shift == 0) {
                for (int y = 0; y < mh; ++y) {
                    int ab = (oy + y) * atlasWords + wOff;
                    int mb = y * wpr;
                    for (int wi = 0; wi < wpr; ++wi)
                        if ((atlas[ab + wi] & mask[mb + wi]) != 0) return false;
                }
                return true;
            }
            int rshift = 64 - shift;
            for (int y = 0; y < mh; ++y) {
                int ab = (oy + y) * atlasWords + wOff;
                int mb = y * wpr;
                for (int wi = 0; wi < wpr; ++wi) {
                    ulong bits = mask[mb + wi];
                    if ((atlas[ab + wi] & (bits << shift)) != 0) return false;
                    ulong hi = bits >> rshift;
                    if (hi != 0 && (atlas[ab + wi + 1] & hi) != 0) return false;
                }
            }
            return true;
        }

        static void PlainStampDilated(ulong[] atlas, int atlasWords, int G, int mw, int mh, int ox, int oy, List<Index2i> offs)
        {
            for (int y = 0; y < mh; ++y) {
                for (int x = 0; x < mw; ++x) {
                    int gx = ox + x, gy = oy + y;
                    for (int k = 0; k < offs.Count; ++k) {
                        int tx = gx + offs[k].a, ty = gy + offs[k].b;
                        if ((uint)tx < (uint)G && (uint)ty < (uint)G)
                            atlas[ty * atlasWords + (tx >> 6)] |= 1UL << (tx & 63);
                    }
                }
            }
        }

        static bool PlainTryPackRects(double[] ws, double[] hs, double scale, int G, double pad, int rotCount, out int[] outX, out int[] outY, out int[] outRot)
        {
            var rects = new List<PlainRect>(ws.Length);
            for (int i = 0; i < ws.Length; ++i)
                rects.Add(new PlainRect { Index = i, MinTid = 2 * i, W = ws[i], H = hs[i], BoxArea = ws[i] * hs[i] });
            rects.Sort((a, b) => {
                int cmp = b.BoxArea.CompareTo(a.BoxArea);
                if (cmp != 0) return cmp;
                cmp = Math.Max(b.W, b.H).CompareTo(Math.Max(a.W, a.H));
                if (cmp != 0) return cmp;
                return a.MinTid.CompareTo(b.MinTid);
            });

            double padCellsF = pad * G;
            int margin = (int)Math.Ceiling(padCellsF);
            int maxCoord = G - margin;
            int atlasWords = (G + 63) >> 6;
            var atlas = new ulong[G * atlasWords];
            var dilateOffsets = PlainDilateOffsets(padCellsF);
            double sg = scale * G;
            int usedW = margin, usedH = margin;
            outX = new int[rects.Count];
            outY = new int[rects.Count];
            outRot = new int[rects.Count];

            for (int ci = 0; ci < rects.Count; ++ci) {
                int w0 = Math.Max(1, (int)Math.Ceiling(rects[ci].W * sg));
                int h0 = Math.Max(1, (int)Math.Ceiling(rects[ci].H * sg));
                if (margin + w0 > maxCoord && margin + h0 > maxCoord) return false;
                if (margin + Math.Min(w0, h0) > maxCoord) return false;
                int rc = (w0 == 1 && h0 == 1) ? 1 : rotCount;

                if (ci == 0) {
                    int r0 = (margin + w0 <= maxCoord && margin + h0 <= maxCoord) ? 0 : 1;
                    int mw = (r0 & 1) == 1 ? h0 : w0;
                    int mh = (r0 & 1) == 1 ? w0 : h0;
                    if (margin + mw > maxCoord || margin + mh > maxCoord) return false;
                    outX[0] = margin; outY[0] = margin; outRot[0] = r0;
                    PlainStampDilated(atlas, atlasWords, G, mw, mh, margin, margin, dilateOffsets);
                    usedW = margin + mw; usedH = margin + mh;
                    continue;
                }

                int wpr0, wpr1;
                ulong[] mask0 = MakeSolidMask(w0, h0, out wpr0);
                ulong[] mask1 = MakeSolidMask(h0, w0, out wpr1);

                // Step 1: plain scan of [margin, usedW - mw] x [margin, usedH - mh] (no rowRun, no NextRun, no rowFreeX, no seen resume).
                bool placed = false;
                int bx = 0, by = 0, br = 0;
                for (int r = 0; r < rc && !placed; ++r) {
                    bool odd = (r & 1) == 1;
                    int mw = odd ? h0 : w0, mh = odd ? w0 : h0, wpr = odd ? wpr1 : wpr0;
                    ulong[] mask = odd ? mask1 : mask0;
                    int limX = usedW - mw, limY = usedH - mh;
                    if (limX < margin || limY < margin) continue;
                    for (int y = margin; y <= limY && !placed; ++y) {
                        for (int x = margin; x <= limX; ++x) {
                            if (PlainCanPlace(atlas, atlasWords, mask, mw, mh, wpr, x, y)) {
                                bx = x; by = y; br = r; placed = true;
                                break;
                            }
                        }
                    }
                }

                // Step 2: plain scan of expansion border minimizing nw * nh then max(nw, nh).
                if (!placed) {
                    int bestArea = int.MaxValue, bestMax = int.MaxValue;
                    for (int r = 0; r < rc; ++r) {
                        bool odd = (r & 1) == 1;
                        int mw = odd ? h0 : w0, mh = odd ? w0 : h0, wpr = odd ? wpr1 : wpr0;
                        ulong[] mask = odd ? mask1 : mask0;
                        int maxX = maxCoord - mw, maxY = maxCoord - mh;
                        if (maxX < margin || maxY < margin) continue;
                        int intLimY = usedH - mh;
                        int intSkipX = Math.Max(margin, usedW - mw + 1);
                        for (int y = margin; y <= maxY; ++y) {
                            int nh = Math.Max(usedH, y + mh) - margin;
                            int xStart = y <= intLimY ? intSkipX : margin;
                            if (xStart > maxX) continue;
                            int minNw = Math.Max(usedW, xStart + mw) - margin;
                            if (nh * minNw > bestArea) { if (y > intLimY) break; continue; }
                            for (int x = xStart; x <= maxX; ++x) {
                                int nw = Math.Max(usedW, x + mw) - margin;
                                int area = nw * nh;
                                if (area > bestArea) break;
                                int mx = Math.Max(nw, nh);
                                if (area == bestArea && mx >= bestMax) continue;
                                if (PlainCanPlace(atlas, atlasWords, mask, mw, mh, wpr, x, y)) {
                                    bestArea = area; bestMax = mx;
                                    bx = x; by = y; br = r; placed = true;
                                    break;
                                }
                            }
                        }
                    }
                }

                if (!placed) return false;
                int cmw = (br & 1) == 1 ? h0 : w0;
                int cmh = (br & 1) == 1 ? w0 : h0;
                outX[ci] = bx; outY[ci] = by; outRot[ci] = br;
                PlainStampDilated(atlas, atlasWords, G, cmw, cmh, bx, by, dilateOffsets);
                if (bx + cmw > usedW) usedW = bx + cmw;
                if (by + cmh > usedH) usedH = by + cmh;
            }
            return true;
        }

        [Fact]
        public void UVOutlinePacker_MatchesPlainOutlineReference_120SeededCases()
        {
            double[] paddings = { 0.0, 1.0 / 256.0, 1.0 / 64.0, 0.01, 0.001 };
            var rng = new Random(481702);
            const int G = 128;
            var dummyMesh = RectMesh(new[] { 1.0 }, new[] { 1.0 });
            for (int tc = 0; tc < 120; ++tc) {
                int n = 5 + rng.Next(296); // 5..300 rectangles
                int mode = tc % 3;
                double pad = paddings[tc % paddings.Length];
                double[] w, h;
                GenerateRects(rng, n, mode, out w, out h);

                // Pick a realistic tight scale near 75% grid area fill (capped by longest side) so Step 1 interior fits,
                // equal-mask resume across growing (usedW, usedH), and Step 2 expansion border are all heavily exercised.
                double totalArea = 0, maxDim = 0;
                for (int i = 0; i < n; ++i) {
                    totalArea += w[i] * h[i];
                    if (w[i] > maxDim) maxDim = w[i];
                }
                int margin = (int)Math.Ceiling(pad * G);
                double usableFrac = (double)(G - 2 * margin) / G;
                double sArea = Math.Sqrt(0.65 * usableFrac * usableFrac / totalArea);
                double sDim = (usableFrac - 2.0 / G) / maxDim;
                double scale = Math.Min(sArea, sDim);
                if (!(scale > 0)) continue;

                var op = new UVOutlinePacker(dummyMesh) { AllowFourRotations = true };
                int[] fastX, fastY, fastRot;
                bool fastOk = op.TryPackAtScaleForTest(w, h, scale, G, pad, out fastX, out fastY, out fastRot);

                int[] plainX, plainY, plainRot;
                bool plainOk = PlainTryPackRects(w, h, scale, G, pad, 4, out plainX, out plainY, out plainRot);

                Assert.True(plainOk == fastOk, $"case {tc} (n={n}, mode={mode}, pad={pad}): plainOk={plainOk} fastOk={fastOk}");
                if (plainOk) {
                    Assert.Equal(plainX, fastX);
                    Assert.Equal(plainY, fastY);
                    Assert.Equal(plainRot, fastRot);
                }
            }
        }
    }
}
