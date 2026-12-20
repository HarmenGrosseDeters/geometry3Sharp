// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.IO;
using System.IO.Compression;
using System.Threading;
using g3;
using gs;

namespace g3cli.Sculptor
{
    /// <summary>
    /// Deterministic, zero-dependency 4-view orthographic software renderer (FRONT, SIDE, TOP, ISO)
    /// producing a 2x2 RGB PNG contact sheet framed strictly from triangle bounds.
    /// Uses flat shading, two-light directional illumination, crease/silhouette edge darkening,
    /// an orientation triad, and a compact built-in 5x7 bitmap label font.
    /// </summary>
    public static class SculptRenderer
    {
        struct ViewSpec
        {
            public string Label;
            public int TileX;
            public int TileY;
            public Vector3d Right;
            public Vector3d Up;
            public Vector3d Forward; // points from scene toward camera
        }

        static readonly ViewSpec[] Views = {
            // Front: camera at -Y looking +Y, +Z up
            new ViewSpec { Label = "FRONT", TileX = 0, TileY = 0, Right = Vector3d.AxisX, Up = Vector3d.AxisZ, Forward = -Vector3d.AxisY },
            // Side: camera at +X looking -X, +Z up
            new ViewSpec { Label = "SIDE", TileX = 1, TileY = 0, Right = Vector3d.AxisY, Up = Vector3d.AxisZ, Forward = Vector3d.AxisX },
            // Top: camera at +Z looking -Z, +Y up
            new ViewSpec { Label = "TOP", TileX = 0, TileY = 1, Right = Vector3d.AxisX, Up = Vector3d.AxisY, Forward = Vector3d.AxisZ },
            // Iso: fixed isometric camera from (+1, -1, +1), +Z up
            BuildIsoView()
        };

        static ViewSpec BuildIsoView()
        {
            Vector3d forward = new Vector3d(1.0, -1.0, 1.0).Normalized;
            Vector3d right = Vector3d.AxisZ.Cross(forward).Normalized;
            Vector3d up = forward.Cross(right).Normalized;
            return new ViewSpec { Label = "ISO", TileX = 1, TileY = 1, Right = right, Up = up, Forward = forward };
        }

        static readonly uint[] CrcTable = BuildCrcTable();

        public static byte[] RenderQuadViewPng(DMesh3 mesh, int size, CancellationToken ct)
        {
            if (size < SculptLimits.MinRenderSize || size > SculptLimits.MaxRenderSize)
                throw SculptValidation.Invalid($"'size' must be in [{SculptLimits.MinRenderSize}, {SculptLimits.MaxRenderSize}], got {size}");

            int tile = size / 2;
            int imgW = tile * 2;
            int imgH = tile * 2;
            byte[] rgb = new byte[imgW * imgH * 3];

            // Soft neutral background (#F3F5F8)
            for (int i = 0; i < imgW * imgH; ++i) {
                rgb[3 * i + 0] = 243;
                rgb[3 * i + 1] = 245;
                rgb[3 * i + 2] = 248;
            }

            if (mesh.TriangleCount > 0) {
                AxisAlignedBox3d bounds = MeshRepairMetrics.TriangleBounds(mesh);
                Vector3d center = bounds.Center;
                double diag = bounds.DiagonalLength;
                double radius = diag > 0 && double.IsFinite(diag) ? 0.5 * diag * 1.15 : 1.0;

                // Scale by a power of two into O(1) range so 2^k-scaled inputs produce bit-identical
                // normals, depth buffer comparisons, and crease/silhouette edges without float overflow/underflow.
                int scaleExp = (radius > 0 && double.IsFinite(radius)) ? -Math.ILogB(radius) : 0;
                double scaledDiag = Math.ScaleB(diag, scaleExp);
                double scaledRadius = Math.ScaleB(radius, scaleExp);

                // Precompute per-triangle vertices and unit normals once across all 4 views.
                var triIds = new List<int>(mesh.TriangleCount);
                foreach (int tid in mesh.TriangleIndices())
                    triIds.Add(tid);

                var triA = new Vector3d[triIds.Count];
                var triB = new Vector3d[triIds.Count];
                var triC = new Vector3d[triIds.Count];
                var triN = new Vector3d[triIds.Count];
                for (int i = 0; i < triIds.Count; ++i) {
                    Index3i tv = mesh.GetTriangle(triIds[i]);
                    Vector3d a = ScaleVecPow2(mesh.GetVertex(tv.a) - center, scaleExp);
                    Vector3d b = ScaleVecPow2(mesh.GetVertex(tv.b) - center, scaleExp);
                    Vector3d c = ScaleVecPow2(mesh.GetVertex(tv.c) - center, scaleExp);
                    Vector3d n = (b - a).Cross(c - a);
                    double len = n.Length;
                    triA[i] = a;
                    triB[i] = b;
                    triC[i] = c;
                    triN[i] = len > 0 ? n / len : Vector3d.Zero;
                }

                foreach (ViewSpec view in Views) {
                    ct.ThrowIfCancellationRequested();
                    RenderTile(rgb, imgW, tile, view, scaledRadius, scaledDiag, triA, triB, triC, triN, ct);
                }
            } else {
                foreach (ViewSpec view in Views)
                    DrawLabel(rgb, imgW, view.TileX * tile + 10, view.TileY * tile + 10, view.Label, 40, 48, 60);
            }

            // Crisp tile divider cross (#CBD2DA)
            for (int x = 0; x < imgW; ++x) {
                SetPixel(rgb, imgW, imgH, x, tile, 203, 210, 218);
                SetPixel(rgb, imgW, imgH, x, Math.Max(0, tile - 1), 203, 210, 218);
            }
            for (int y = 0; y < imgH; ++y) {
                SetPixel(rgb, imgW, imgH, tile, y, 203, 210, 218);
                SetPixel(rgb, imgW, imgH, Math.Max(0, tile - 1), y, 203, 210, 218);
            }

            return EncodePngRgb(rgb, imgW, imgH);
        }

        static Vector3d ScaleVecPow2(Vector3d v, int exp)
        {
            return exp == 0 ? v : new Vector3d(Math.ScaleB(v.x, exp), Math.ScaleB(v.y, exp), Math.ScaleB(v.z, exp));
        }

        static void RenderTile(
            byte[] rgb, int imgW, int tile, ViewSpec view, double radius, double diag,
            Vector3d[] triA, Vector3d[] triB, Vector3d[] triC, Vector3d[] triN, CancellationToken ct)
        {
            int ox = view.TileX * tile;
            int oy = view.TileY * tile;
            int count = tile * tile;
            var depth = new float[count];
            var hitIdx = new int[count];
            var tileRgb = new byte[count * 3];

            for (int i = 0; i < count; ++i) {
                depth[i] = float.NegativeInfinity;
                hitIdx[i] = -1;
                tileRgb[3 * i + 0] = 243;
                tileRgb[3 * i + 1] = 245;
                tileRgb[3 * i + 2] = 248;
            }

            // Light directions defined in camera space (right, up, forward-toward-camera).
            Vector3d keyLight = new Vector3d(0.45, 0.55, 0.70).Normalized;
            Vector3d fillLight = new Vector3d(-0.55, -0.25, 0.50).Normalized;
            Vector3d viewDir = new Vector3d(0.0, 0.0, 1.0);
            Vector3d halfKey = (keyLight + viewDir).Normalized;

            double scale = (0.5 * tile) / radius;
            double cx = 0.5 * (tile - 1);
            double cy = 0.5 * (tile - 1);

            for (int i = 0; i < triA.Length; ++i) {
                if ((i & 1023) == 0)
                    ct.ThrowIfCancellationRequested();

                Vector3d n = triN[i];
                if (n.LengthSquared == 0)
                    continue;

                double ax = triA[i].Dot(view.Right) * scale + cx;
                double ay = cy - triA[i].Dot(view.Up) * scale;
                double az = triA[i].Dot(view.Forward);

                double bx = triB[i].Dot(view.Right) * scale + cx;
                double by = cy - triB[i].Dot(view.Up) * scale;
                double bz = triB[i].Dot(view.Forward);

                double dx = triC[i].Dot(view.Right) * scale + cx;
                double dy = cy - triC[i].Dot(view.Up) * scale;
                double dz = triC[i].Dot(view.Forward);

                double area = (bx - ax) * (dy - ay) - (by - ay) * (dx - ax);
                if (Math.Abs(area) < 1e-12)
                    continue;

                double nDotF = n.Dot(view.Forward);
                // Orient normal toward camera for double-sided visibility; shade slightly darker on backfaces if ever seen.
                double nx = n.Dot(view.Right);
                double ny = n.Dot(view.Up);
                double nz = nDotF;
                bool back = nz < 0;
                if (back) {
                    nx = -nx;
                    ny = -ny;
                    nz = -nz;
                }
                Vector3d nv = new Vector3d(nx, ny, nz);

                double diffKey = Math.Max(0.0, nv.Dot(keyLight));
                double diffFill = Math.Max(0.0, nv.Dot(fillLight));
                double spec = Math.Pow(Math.Max(0.0, nv.Dot(halfKey)), 20.0) * 0.14;
                double shade = MathUtil.Clamp(0.26 + 0.62 * diffKey + 0.22 * diffFill + spec, 0.0, 1.0);

                // Warm ceramic-stone base albedo (distinct cool tint if backface ever exposed).
                double br = back ? 168.0 : 214.0;
                double bg = back ? 120.0 : 208.0;
                double bb = back ? 120.0 : 196.0;
                byte cr = (byte)MathUtil.Clamp(Math.Round(br * shade + 18.0 * spec * 10.0), 0, 255);
                byte cg = (byte)MathUtil.Clamp(Math.Round(bg * shade + 16.0 * spec * 10.0), 0, 255);
                byte cb = (byte)MathUtil.Clamp(Math.Round(bb * shade + 14.0 * spec * 10.0), 0, 255);

                int minX = Math.Max(0, (int)Math.Floor(Math.Min(ax, Math.Min(bx, dx))));
                int maxX = Math.Min(tile - 1, (int)Math.Ceiling(Math.Max(ax, Math.Max(bx, dx))));
                int minY = Math.Max(0, (int)Math.Floor(Math.Min(ay, Math.Min(by, dy))));
                int maxY = Math.Min(tile - 1, (int)Math.Ceiling(Math.Max(ay, Math.Max(by, dy))));

                double invArea = 1.0 / area;
                for (int y = minY; y <= maxY; ++y) {
                    double py = y + 0.5;
                    int row = y * tile;
                    for (int x = minX; x <= maxX; ++x) {
                        double px = x + 0.5;
                        double w0 = ((bx - px) * (dy - py) - (by - py) * (dx - px)) * invArea;
                        double w1 = ((dx - px) * (ay - py) - (dy - py) * (ax - px)) * invArea;
                        double w2 = 1.0 - w0 - w1;
                        if (w0 < -1e-6 || w1 < -1e-6 || w2 < -1e-6)
                            continue;

                        float z = (float)(w0 * az + w1 * bz + w2 * dz);
                        int p = row + x;
                        if (z > depth[p]) {
                            depth[p] = z;
                            hitIdx[p] = i;
                            tileRgb[3 * p + 0] = cr;
                            tileRgb[3 * p + 1] = cg;
                            tileRgb[3 * p + 2] = cb;
                        }
                    }
                }
            }

            // Silhouette, depth-jump (bore rims / steps), and crease edge darkening.
            const double cosCrease = 0.927; // ~22 deg dihedral
            float depthJump = (float)(diag > 0 ? 0.025 * diag : 1e-3);
            for (int y = 0; y < tile; ++y) {
                int row = y * tile;
                for (int x = 0; x < tile; ++x) {
                    int p = row + x;
                    int t0 = hitIdx[p];
                    if (t0 < 0)
                        continue;

                    bool silhouette = false;
                    bool crease = false;
                    float z0 = depth[p];
                    Vector3d n0 = triN[t0];

                    if (x > 0) CheckNeighbor(p - 1);
                    if (x + 1 < tile) CheckNeighbor(p + 1);
                    if (y > 0) CheckNeighbor(p - tile);
                    if (y + 1 < tile) CheckNeighbor(p + tile);

                    if (silhouette) {
                        tileRgb[3 * p + 0] = 36;
                        tileRgb[3 * p + 1] = 44;
                        tileRgb[3 * p + 2] = 56;
                    } else if (crease) {
                        tileRgb[3 * p + 0] = (byte)(tileRgb[3 * p + 0] * 55 / 100);
                        tileRgb[3 * p + 1] = (byte)(tileRgb[3 * p + 1] * 55 / 100);
                        tileRgb[3 * p + 2] = (byte)(tileRgb[3 * p + 2] * 55 / 100);
                    }

                    void CheckNeighbor(int q)
                    {
                        int t1 = hitIdx[q];
                        if (t1 < 0) {
                            silhouette = true;
                            return;
                        }
                        if (t1 == t0)
                            return;
                        if (Math.Abs(depth[q] - z0) > depthJump) {
                            silhouette = true;
                            return;
                        }
                        if (Math.Abs(n0.Dot(triN[t1])) < cosCrease)
                            crease = true;
                    }
                }
            }

            // Blit tile into contact sheet.
            for (int y = 0; y < tile; ++y) {
                int srcRow = y * tile * 3;
                int dstRow = ((oy + y) * imgW + ox) * 3;
                Buffer.BlockCopy(tileRgb, srcRow, rgb, dstRow, tile * 3);
            }

            // View label & orientation triad.
            DrawLabel(rgb, imgW, ox + 10, oy + 10, view.Label, 38, 46, 58);
            DrawTriad(rgb, imgW, tile * 2, ox + tile - 32, oy + tile - 32, view);
        }

        static void DrawTriad(byte[] rgb, int imgW, int imgH, int cx, int cy, ViewSpec view)
        {
            const double len = 20.0;
            DrawLine(rgb, imgW, imgH, cx, cy, cx + (int)Math.Round(Vector3d.AxisX.Dot(view.Right) * len), cy - (int)Math.Round(Vector3d.AxisX.Dot(view.Up) * len), 200, 50, 50);
            DrawLine(rgb, imgW, imgH, cx, cy, cx + (int)Math.Round(Vector3d.AxisY.Dot(view.Right) * len), cy - (int)Math.Round(Vector3d.AxisY.Dot(view.Up) * len), 46, 150, 72);
            DrawLine(rgb, imgW, imgH, cx, cy, cx + (int)Math.Round(Vector3d.AxisZ.Dot(view.Right) * len), cy - (int)Math.Round(Vector3d.AxisZ.Dot(view.Up) * len), 45, 95, 200);
        }

        static void DrawLine(byte[] rgb, int w, int h, int x0, int y0, int x1, int y1, byte r, byte g, byte b)
        {
            int dx = Math.Abs(x1 - x0), sx = x0 < x1 ? 1 : -1;
            int dy = -Math.Abs(y1 - y0), sy = y0 < y1 ? 1 : -1;
            int err = dx + dy;
            while (true) {
                SetPixel(rgb, w, h, x0, y0, r, g, b);
                if (x0 == x1 && y0 == y1) break;
                int e2 = 2 * err;
                if (e2 >= dy) { err += dy; x0 += sx; }
                if (e2 <= dx) { err += dx; y0 += sy; }
            }
        }

        static void SetPixel(byte[] rgb, int w, int h, int x, int y, byte r, byte g, byte b)
        {
            if (x < 0 || x >= w || y < 0 || y >= h)
                return;
            int idx = (y * w + x) * 3;
            rgb[idx + 0] = r;
            rgb[idx + 1] = g;
            rgb[idx + 2] = b;
        }

        static void DrawLabel(byte[] rgb, int imgW, int x0, int y0, string text, byte r, byte g, byte b)
        {
            int scale = imgW >= 512 ? 2 : 1;
            int cx = x0;
            foreach (char ch in text) {
                byte[] glyph = GetGlyph5x7(ch);
                for (int row = 0; row < 7; ++row) {
                    byte bits = glyph[row];
                    for (int col = 0; col < 5; ++col) {
                        if ((bits & (1 << (4 - col))) == 0)
                            continue;
                        for (int sy = 0; sy < scale; ++sy)
                            for (int sx = 0; sx < scale; ++sx)
                                SetPixel(rgb, imgW, imgW, cx + col * scale + sx, y0 + row * scale + sy, r, g, b);
                    }
                }
                cx += 6 * scale;
            }
        }

        static byte[] GetGlyph5x7(char c)
        {
            switch (c) {
                case 'D': return new byte[] { 0x1E, 0x11, 0x11, 0x11, 0x11, 0x11, 0x1E };
                case 'E': return new byte[] { 0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x1F };
                case 'F': return new byte[] { 0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x10 };
                case 'I': return new byte[] { 0x0E, 0x04, 0x04, 0x04, 0x04, 0x04, 0x0E };
                case 'N': return new byte[] { 0x11, 0x19, 0x15, 0x13, 0x11, 0x11, 0x11 };
                case 'O': return new byte[] { 0x0E, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E };
                case 'P': return new byte[] { 0x1E, 0x11, 0x11, 0x1E, 0x10, 0x10, 0x10 };
                case 'R': return new byte[] { 0x1E, 0x11, 0x11, 0x1E, 0x14, 0x12, 0x11 };
                case 'S': return new byte[] { 0x0F, 0x10, 0x10, 0x0E, 0x01, 0x01, 0x1E };
                case 'T': return new byte[] { 0x1F, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04 };
                default:  return new byte[] { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 };
            }
        }

        // Minimal deterministic PNG encoder (RGB 8-bit, filter 0, zlib via BCL).
        static byte[] EncodePngRgb(byte[] rgb, int width, int height)
        {
            using var output = new MemoryStream();
            output.Write(new byte[] { 137, 80, 78, 71, 13, 10, 26, 10 });

            byte[] ihdr = new byte[13];
            WriteBE32(ihdr, 0, (uint)width);
            WriteBE32(ihdr, 4, (uint)height);
            ihdr[8] = 8;  // bit depth
            ihdr[9] = 2;  // color type RGB
            ihdr[10] = 0; // compression deflate
            ihdr[11] = 0; // filter adaptive
            ihdr[12] = 0; // no interlace
            WriteChunk(output, "IHDR", ihdr);

            byte[] idat;
            using (var compressed = new MemoryStream()) {
                using (var zlib = new ZLibStream(compressed, CompressionLevel.Optimal, leaveOpen: true)) {
                    int rowBytes = width * 3;
                    for (int y = 0; y < height; ++y) {
                        zlib.WriteByte(0); // filter type None
                        zlib.Write(rgb, y * rowBytes, rowBytes);
                    }
                }
                idat = compressed.ToArray();
            }
            WriteChunk(output, "IDAT", idat);
            WriteChunk(output, "IEND", Array.Empty<byte>());
            return output.ToArray();
        }

        static void WriteChunk(Stream s, string type, byte[] data)
        {
            byte[] lenBuf = new byte[4];
            WriteBE32(lenBuf, 0, (uint)data.Length);
            s.Write(lenBuf, 0, 4);

            byte[] typeBytes = System.Text.Encoding.ASCII.GetBytes(type);
            s.Write(typeBytes, 0, 4);
            if (data.Length > 0)
                s.Write(data, 0, data.Length);

            uint crc = 0xFFFFFFFFu;
            crc = UpdateCrc(crc, typeBytes, 0, 4);
            if (data.Length > 0)
                crc = UpdateCrc(crc, data, 0, data.Length);
            crc ^= 0xFFFFFFFFu;

            byte[] crcBuf = new byte[4];
            WriteBE32(crcBuf, 0, crc);
            s.Write(crcBuf, 0, 4);
        }

        static void WriteBE32(byte[] buf, int offset, uint val)
        {
            buf[offset + 0] = (byte)((val >> 24) & 0xFF);
            buf[offset + 1] = (byte)((val >> 16) & 0xFF);
            buf[offset + 2] = (byte)((val >> 8) & 0xFF);
            buf[offset + 3] = (byte)(val & 0xFF);
        }

        static uint[] BuildCrcTable()
        {
            var table = new uint[256];
            for (uint n = 0; n < 256; ++n) {
                uint c = n;
                for (int k = 0; k < 8; ++k)
                    c = (c & 1) != 0 ? (0xEDB88320u ^ (c >> 1)) : (c >> 1);
                table[n] = c;
            }
            return table;
        }

        static uint UpdateCrc(uint crc, byte[] buf, int offset, int count)
        {
            for (int i = 0; i < count; ++i)
                crc = CrcTable[(crc ^ buf[offset + i]) & 0xFF] ^ (crc >> 8);
            return crc;
        }
    }
}
