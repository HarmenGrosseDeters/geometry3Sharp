// The inputs of the second round (#3204): the terrain block of each place as it is, with a closed hollow (a seam body cut out below the surface, its cover down to 0.3 m)
// and with a tunnel that is open at two sides and at the surface where a dipping seam daylights.
using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using LigniteDesktop;

static partial class Program
{
    public sealed class Ground { public int Id; public string Class, Kind; public DMesh3 Mesh; public DMesh3 Plain; public Func<double, double, double> Height; }

    /// <summary> ids 8 to 11: two corners where four map tiles meet and two places with a wall of at least 60 degrees in the 1 m samples, drawn with a fixed seed </summary>
    static List<Block> PickHardPlaces(DgmTileStore s)
    {
        var res = new List<Block>(); var rng = new SplitMix(32042); int nx = (int)(s.WidthMetres / 1000), ny = (int)(s.HeightMetres / 1000);
        double Relief(int x, int y, out double steepest) { double lo = double.MaxValue, hi = double.MinValue; steepest = 0; for (int j = -30; j <= 30; j += 2) for (int i = -30; i <= 30; i += 2) { double h = H(s, x + i, y + j); lo = Math.Min(lo, h); hi = Math.Max(hi, h); steepest = Math.Max(steepest, Math.Max(Math.Abs(H(s, x + i + 1, y + j) - h), Math.Abs(H(s, x + i, y + j + 1) - h))); } return hi - lo; }
        for (int guard = 0; res.Count < 2 && guard < 10000; ++guard) { int x = 1000 * (1 + (int)(rng.Next() * (nx - 1))), y = 1000 * (1 + (int)(rng.Next() * (ny - 1))); double r = Relief(x, y, out _); if (r > 2 && r < 60) res.Add(new Block("tileseam", x, y, r)); }
        for (int guard = 0; res.Count < 4 && guard < 400000; ++guard) { int x = 300 + (int)(rng.Next() * (s.WidthMetres - 600)), y = 300 + (int)(rng.Next() * (s.HeightMetres - 600)); if (Math.Abs(H(s, x + 1, y) - H(s, x, y)) < 1.8) continue; double r = Relief(x, y, out double st); if (st >= 1.8 && r < 60) res.Add(new Block("wall", x, y, r)); }
        return res;
    }

    static List<Ground> Grounds(DgmTileStore s, int id, Block b)
        => MakeGrounds(id, b.Class, (x, y) => H(s, b.X + x, b.Y + y), 32, 1);

    static List<Ground> MakeGrounds(int id, string cls, Func<double, double, double> h, int half, int cell)
    {
        double low = double.MaxValue, mean = 0; int n = 0; for (int j = -half; j <= half; j += cell) for (int i = -half; i <= half; i += cell) { double z = h(i, j); low = Math.Min(low, z); mean += z; ++n; } mean /= n;
        var plain = PitSolids.TerrainBlock(h, -half, -half, half, half, cell, low - 20);
        var res = new List<Ground> { new Ground { Id = id, Class = cls, Kind = "plain", Mesh = plain, Plain = plain, Height = h } };
        DMesh3 Seam(int reach, Func<double, double, double> roof, Func<double, double, double> thick)
        {
            int k = 2 * reach / cell + 1; var top = new GeoGrid(-reach, -reach, cell, k, k); var bot = new GeoGrid(-reach, -reach, cell, k, k);
            for (int j = 0; j < k; ++j) for (int i = 0; i < k; ++i) { double x = -reach + i * cell, y = -reach + j * cell; top.Z[j * k + i] = (float)roof(x, y); bot.Z[j * k + i] = (float)(roof(x, y) - thick(x, y)); }
            var g = new GeologyModel { Basis = "probe" }; g.Layers.Add(new GeoLayer { Name = "seam", Cls = 3, Top = top, Base = bot }); return g.BuildLayerSolid(0);
        }
        void Cut(string kind, DMesh3 seam)
        {
            var bo = new ExactMeshBoolean(plain, seam, ExactMeshBoolean.Operations.Difference) { SafeRounding = true }; bool ok = bo.Compute(); string clean = ok ? Clean(bo.Result) : bo.Status.ToString();
            var sh = ok && clean == "" ? Shells(bo.Result) : (0, 0); if (ok && clean == "" && (kind == "hollow" ? sh.Item2 >= 1 : sh.Item2 == 0)) res.Add(new Ground { Id = id, Class = cls, Kind = kind, Mesh = bo.Result, Plain = plain, Height = h }); else Row(new { kind = "ground-skipped", id, cls, ground = kind, clean, shells = sh.ToString() });
        }
        // a sheet parallel to the surface, 3 m below it at one side and 0.3 m at the other, up to 5 m thick and pinching out at a third side: a hollow without an opening
        int r = half * 5 / 8 / cell * cell;
        Cut("hollow", Seam(r, (x, y) => h(x, y) - (1.65 + 1.35 * x / r), (x, y) => 5.0 * (y + r) / (2 * r)));
        // a dipping seam of 3 m that runs through the whole block and comes out at the surface: thin wedges, openings, loose pieces
        Cut("outcrop", Seam(half + 2 * cell, (x, y) => mean + 0.05 * x + 0.02 * y + 0.3 * (h(x, y) - mean) - 0.2, (x, y) => 3));
        return res;
    }

    /// <summary> number of separate shells, and how many of them enclose a hollow (negative volume) </summary>
    static (int shells, int hollows) Shells(DMesh3 m)
    {
        var cc = new MeshConnectedComponents(m); cc.FindConnectedT(); int neg = 0;
        foreach (var c in cc) { double v = 0; Vector3d o = m.GetVertex(m.GetTriangle(c.Indices[0]).a); foreach (int t in c.Indices) { var q = m.GetTriangle(t); v += (m.GetVertex(q.a) - o).Dot((m.GetVertex(q.b) - o).Cross(m.GetVertex(q.c) - o)); } if (v < 0) ++neg; }
        return (cc.Count, neg);
    }

    static double WavyHeight(double x, double y) => 100 + Math.Round(100 * (4 * Math.Sin(0.13 * x + 0.05 * y) + 2 * Math.Cos(0.21 * y) + (x > 5 ? 6 : 0))) / 100;       // centimetre steps like the map, and a wall
}
