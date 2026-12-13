using System;
using Cleavestone.Core.Geometry;
using g3;
using Godot;

namespace Cleavestone.Godot.Scripts;

public static class ProceduralAtlasBaker
{
    public static StandardMaterial3D BakeColossusRuneAtlas(UvAtlasBundle atlas, bool staggered, int size = 512)
    {
        byte[] albedo = new byte[size * size * 4];
        byte[] emission = new byte[size * size * 4];
        bool[] mask = new bool[size * size];

        // Fill dark slate base
        for (int i = 0; i < size * size; i++)
        {
            int o = i * 4;
            albedo[o] = 48;
            albedo[o + 1] = 52;
            albedo[o + 2] = 60;
            albedo[o + 3] = 255;
            emission[o + 3] = 255;
        }

        DMesh3 mesh = atlas.AtlasMesh;
        Vector2d[] uvs = atlas.Uvs;
        var bounds = mesh.CachedBounds;

        foreach (int tid in mesh.TriangleIndices())
        {
            Index3i tri = mesh.GetTriangle(tid);
            if (tri.a >= uvs.Length || tri.b >= uvs.Length || tri.c >= uvs.Length)
                continue;

            Vector2d u0 = uvs[tri.a] * (size - 1);
            Vector2d u1 = uvs[tri.b] * (size - 1);
            Vector2d u2 = uvs[tri.c] * (size - 1);

            Vector3d p0 = mesh.GetVertex(tri.a);
            Vector3d p1 = mesh.GetVertex(tri.b);
            Vector3d p2 = mesh.GetVertex(tri.c);
            Vector3d n = mesh.GetTriNormal(tid);

            int minX = Math.Clamp((int)Math.Floor(Math.Min(u0.x, Math.Min(u1.x, u2.x))) - 1, 0, size - 1);
            int maxX = Math.Clamp((int)Math.Ceiling(Math.Max(u0.x, Math.Max(u1.x, u2.x))) + 1, 0, size - 1);
            int minY = Math.Clamp((int)Math.Floor(Math.Min(u0.y, Math.Min(u1.y, u2.y))) - 1, 0, size - 1);
            int maxY = Math.Clamp((int)Math.Ceiling(Math.Max(u0.y, Math.Max(u1.y, u2.y))) + 1, 0, size - 1);

            double area = EdgeFunc(u0, u1, u2);
            if (Math.Abs(area) < 1e-6) continue;
            double invArea = 1.0 / area;

            for (int py = minY; py <= maxY; py++)
            {
                for (int px = minX; px <= maxX; px++)
                {
                    var pt = new Vector2d(px + 0.5, py + 0.5);
                    double w0 = EdgeFunc(u1, u2, pt) * invArea;
                    double w1 = EdgeFunc(u2, u0, pt) * invArea;
                    double w2 = EdgeFunc(u0, u1, pt) * invArea;
                    if (w0 < -0.02 || w1 < -0.02 || w2 < -0.02)
                        continue;

                    Vector3d wp = p0 * w0 + p1 * w1 + p2 * w2;
                    double ny = (wp.y - bounds.Min.y) / Math.Max(0.1, bounds.Height);
                    double nx = (wp.x - bounds.Min.x) / Math.Max(0.1, bounds.Width);
                    double nz = (wp.z - bounds.Min.z) / Math.Max(0.1, bounds.Depth);

                    // Chiseled basalt armor grain + bronze trim bands + geometric arcane rune sigils
                    double grain = Math.Sin(wp.x * 19.0 + wp.y * 13.0) * Math.Cos(wp.z * 17.0 - wp.y * 11.0);
                    float r = 64f + (float)(grain * 10.0);
                    float g = 68f + (float)(grain * 10.0);
                    float b = 76f + (float)(grain * 12.0);

                    // Carved block joints
                    bool mortar = Math.Abs((ny * 4.0) - Math.Round(ny * 4.0)) < 0.045 ||
                                  Math.Abs((nx * 3.0) - Math.Round(nx * 3.0)) < 0.04;
                    if (mortar)
                    {
                        r *= 0.58f;
                        g *= 0.58f;
                        b *= 0.62f;
                    }

                    // Bronze shoulder & belt trim rings
                    bool trimBand = Math.Abs(ny - 0.88) < 0.05 || Math.Abs(ny - 0.12) < 0.04;
                    if (trimBand)
                    {
                        r = 152f;
                        g = 118f;
                        b = 58f;
                    }

                    // Baked arcane chest & back glyph runes inside UV atlas
                    double dx = nx - 0.5;
                    double dy = ny - 0.56;
                    double ringR = Math.Sqrt(dx * dx + dy * dy);
                    bool chestSigil = Math.Abs(n.z) > 0.4 &&
                                      (Math.Abs(ringR - 0.22) < 0.024 ||
                                       Math.Abs(Math.Abs(dx) + Math.Abs(dy) - 0.14) < 0.018);
                    bool sideRunes = Math.Abs(n.x) > 0.4 &&
                                     (Math.Abs(ny - 0.48) < 0.020 || Math.Abs(nz - 0.5) < 0.022) &&
                                     ny > 0.25 && ny < 0.78;
                    bool staggerCracks = staggered && Math.Abs(Math.Sin(wp.x * 13.0 + wp.y * 16.0 + wp.z * 11.0)) < 0.048;

                    float er = 0f, eg = 0f, eb = 0f;
                    if (chestSigil || sideRunes || staggerCracks)
                    {
                        if (staggered)
                        {
                            r = 45f; g = 210f; b = 245f;
                            er = 30f; eg = 165f; eb = 215f;
                        }
                        else
                        {
                            r = 235f; g = 168f; b = 38f;
                            er = 195f; eg = 122f; eb = 20f;
                        }
                    }

                    int idx = (py * size + px) * 4;
                    albedo[idx] = (byte)Math.Clamp(r, 0f, 255f);
                    albedo[idx + 1] = (byte)Math.Clamp(g, 0f, 255f);
                    albedo[idx + 2] = (byte)Math.Clamp(b, 0f, 255f);
                    albedo[idx + 3] = 255;

                    emission[idx] = (byte)Math.Clamp(er, 0f, 255f);
                    emission[idx + 1] = (byte)Math.Clamp(eg, 0f, 255f);
                    emission[idx + 2] = (byte)Math.Clamp(eb, 0f, 255f);
                    emission[idx + 3] = 255;
                    mask[py * size + px] = true;
                }
            }
        }

        // 2-pixel dilation bleed around packed chart borders so mipmap sampling stays clean
        DilateBorders(albedo, mask, size, passes: 2);
        DilateBorders(emission, mask, size, passes: 2);

        var albedoImg = Image.CreateFromData(size, size, false, Image.Format.Rgba8, albedo);
        var emissImg = Image.CreateFromData(size, size, false, Image.Format.Rgba8, emission);

        return new StandardMaterial3D
        {
            AlbedoTexture = ImageTexture.CreateFromImage(albedoImg),
            EmissionEnabled = true,
            Emission = Colors.White,
            EmissionOperator = BaseMaterial3D.EmissionOperatorEnum.Multiply,
            EmissionTexture = ImageTexture.CreateFromImage(emissImg),
            EmissionEnergyMultiplier = staggered ? 1.55f : 1.25f,
            Roughness = 0.62f,
            Metallic = 0.24f
        };
    }

    private static double EdgeFunc(Vector2d a, Vector2d b, Vector2d c) =>
        (c.x - a.x) * (b.y - a.y) - (c.y - a.y) * (b.x - a.x);

    private static void DilateBorders(byte[] pixels, bool[] initialMask, int size, int passes)
    {
        bool[] mask = (bool[])initialMask.Clone();
        for (int pass = 0; pass < passes; pass++)
        {
            bool[] nextMask = (bool[])mask.Clone();
            for (int y = 0; y < size; y++)
            {
                for (int x = 0; x < size; x++)
                {
                    int ci = y * size + x;
                    if (mask[ci]) continue;

                    int sumR = 0, sumG = 0, sumB = 0, count = 0;
                    for (int dz = -1; dz <= 1; dz++)
                    {
                        for (int dx = -1; dx <= 1; dx++)
                        {
                            if (dx == 0 && dz == 0) continue;
                            int nx = x + dx;
                            int ny = y + dz;
                            if (nx < 0 || nx >= size || ny < 0 || ny >= size) continue;
                            int ni = ny * size + nx;
                            if (!mask[ni]) continue;
                            int po = ni * 4;
                            sumR += pixels[po];
                            sumG += pixels[po + 1];
                            sumB += pixels[po + 2];
                            count++;
                        }
                    }

                    if (count > 0)
                    {
                        int co = ci * 4;
                        pixels[co] = (byte)(sumR / count);
                        pixels[co + 1] = (byte)(sumG / count);
                        pixels[co + 2] = (byte)(sumB / count);
                        nextMask[ci] = true;
                    }
                }
            }
            mask = nextMask;
        }
    }
}
