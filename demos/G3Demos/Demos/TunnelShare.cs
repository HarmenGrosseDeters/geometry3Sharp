using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;

namespace G3Demos.Demos
{
    /// <summary>
    /// Replay and share of a dig sequence (docs/internal/design/TUNNEL_DIGGER_GAME.md section 4j): the share code "seed-digs" is the whole sequence, because every step is
    /// deterministic (a small integer generator picks the brush, the position on the 1/16 grid and the axis; the digs are exact Booleans). The same code gives the same
    /// world bits in the browser and natively, which the hash of the world proves. The export joins the chunks by exact unions into one solid (watertight STL).
    /// </summary>
    public static class DigReplay
    {
        public const int MaxDigs = 40;

        public static string Format(uint seed, int digs) => seed + "-" + digs;

        public static bool TryParse(string code, out uint seed, out int digs)
        {
            seed = 0; digs = 0;
            if (string.IsNullOrWhiteSpace(code)) return false;
            string[] parts = code.Trim().Split('-');
            return parts.Length == 2 && uint.TryParse(parts[0], System.Globalization.NumberStyles.None, System.Globalization.CultureInfo.InvariantCulture, out seed)
                && int.TryParse(parts[1], System.Globalization.NumberStyles.None, System.Globalization.CultureInfo.InvariantCulture, out digs) && digs >= 0 && digs <= MaxDigs;
        }

        /// <summary> the i-th dig of a seed: brush, point (inside the world, 1 unit from the sides) and the dominant axis of the direction </summary>
        public static void Step(uint seed, int i, GameWorld w, out Brush brush, out Vector3d p, out Vector3d dir)
        {
            uint rng = seed * 2654435761u + (uint)i * 40503u + 12345u;
            double Next() { rng = rng * 1664525u + 1013904223u; return ((rng >> 8) % 4096) / 4096.0; }
            brush = (Brush)(int)(Next() * 3);
            p = new Vector3d(GameWorld.Snap(1 + Next() * (w.SizeX - 2)), GameWorld.Snap(1 + Next() * (w.SizeY - 2)), GameWorld.Snap(1 + Next() * (w.SizeZ - 2)));
            int axis = (int)(Next() * 3);
            dir = new Vector3d(axis == 0 ? 1 : 0, axis == 1 ? 1 : 0, axis == 2 ? 1 : 0);
        }

        /// <summary> replays the first <paramref name="digs"/> digs of the seed on the world; returns how many were not ok </summary>
        public static int Run(GameWorld w, uint seed, int digs)
        {
            int bad = 0;
            for (int i = 0; i < digs; ++i) {
                Step(seed, i, w, out Brush b, out Vector3d p, out Vector3d d);
                DigOutcome o = w.Dig(b, p, d);
                if (!o.Ok || !o.ChunksSound) ++bad;
            }
            return bad;
        }
    }

    public static class TunnelExport
    {
        /// <summary> the whole world as one watertight solid: the exact union of its chunks; null with an error when a union fails </summary>
        public static DMesh3 Solid(GameWorld w, out string error) => DemoExport.UnionAll(w.World.Chunks, out error);

        /// <summary> binary STL of the world's solid, after the soundness check (closed, manifold, finite, volume > 0) </summary>
        public static byte[] Stl(GameWorld w, out DemoExport.Report report, out DMesh3 solid, out string error)
        {
            report = null;
            solid = Solid(w, out error);
            return solid == null ? null : DemoExport.ToBinaryStl(solid, out report, out error);
        }
    }

    /// <summary> Probe case "tunnelshare": replay a share code on a fresh world and export it (one line, the same natively and in the browser) </summary>
    public static class ShareScript
    {
        public sealed class Params { public uint Seed = 7; public int Digs = 6; public bool Export = true; }

        public static string Run(string json) => CultureScope.Invariant(() => RunCore(json));

        static string RunCore(string json)
        {
            var p = System.Text.Json.JsonSerializer.Deserialize<Params>(json, new System.Text.Json.JsonSerializerOptions { IncludeFields = true, PropertyNameCaseInsensitive = true }) ?? new Params();
            if (p.Digs < 0 || p.Digs > DigReplay.MaxDigs) return "tunnelshare invalid parameters: 0 <= Digs <= " + DigReplay.MaxDigs;
            var w = new GameWorld(16, 16, 8, 4);
            double v0 = w.World.Chunks.Sum(Shapes.Volume);
            int bad = DigReplay.Run(w, p.Seed, p.Digs);
            double removed = v0 - w.World.Chunks.Sum(Shapes.Volume);
            string line = $"tunnelshare code={DigReplay.Format(p.Seed, p.Digs)} digs={w.Digs} bad={bad} removed={removed:G12} chain={w.Chain:x16} out={w.WorldHash()}";
            if (!p.Export) return line;
            byte[] stl = TunnelExport.Stl(w, out DemoExport.Report r, out DMesh3 solid, out string err);
            if (stl == null) return line + " export FAILED " + err;
            return line + $" export ok={r.Ok} tris={r.Triangles} volume={r.Volume:G12} volumeDelta={Math.Abs(r.Volume - (v0 - removed)):E1} stlBytes={stl.Length} solidHash={Shapes.Hash(new[] { solid })}";
        }
    }
}
