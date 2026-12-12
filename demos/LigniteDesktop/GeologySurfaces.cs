using System;
using System.Collections.Generic;
using System.Numerics;

namespace LigniteDesktop
{
    /// <summary> One horizon of the deposit: a surface at a fixed depth below the tilted, faulted reference horizon of <see cref="DgmTileStore.LocalHorizonZRef"/> </summary>
    public sealed class GeoSurfaceDef
    {
        public string Name;
        public double DepthM;
        public Vector3 Color;
        /// <summary> where the depth comes from: a published figure or an assumption of this demo </summary>
        public string Basis;
    }

    public sealed class SubsurfaceMesh
    {
        public Vector3[] Positions = Array.Empty<Vector3>();
        public Vector3[] Colors = Array.Empty<Vector3>();
        public uint[] Indices = Array.Empty<uint>();
    }

    /// <summary>
    /// Procedural subsurface surfaces of the deposit (no data files): the roof and the base of the main seam (Hauptfloez), the two sides of the clay parting
    /// (Zwischenmittel) and the base of the Quaternary cover. Depths are those of the demo's layer table (<c>DgmTileStore.Layers</c>), which approximates the
    /// Lower Rhine lignite succession; they are not surveyed Hambach horizons. Published anchors: Quaternary gravel and sand 10-12 m, Tertiary sands about
    /// 300 m with clay layers, one main seam about 60-70 m thick (steinkern.de excursion report on the Hambach pit), lowest point 411 m below the rim
    /// (de.wikipedia.org/wiki/Tagebau_Hambach). The seam roof at 380 m, the 4 m parting and the sub-layer sequence are assumptions of this demo. The surfaces follow the regional dip and the Erftsprung-style throw of
    /// <see cref="DgmTileStore.LocalHorizonZRef"/>, so the throw of the fault shows as a step.
    /// </summary>
    public static class GeologySurfaces
    {
        public static readonly GeoSurfaceDef[] Defs = {
            new GeoSurfaceDef { Name = "Basis Quartaer (Abraum-Deckschicht)", DepthM = 12.0,  Color = new Vector3(0.55f, 0.75f, 0.30f), Basis = "published: Quaternary 10-12 m" },
            new GeoSurfaceDef { Name = "Flozdach (Hauptfloez oben)",          DepthM = 380.0, Color = new Vector3(0.95f, 0.70f, 0.10f), Basis = "assumed (published: Tertiary sands about 300 m, pit 411 m deep)" },
            new GeoSurfaceDef { Name = "Zwischenmittel oben",                 DepthM = 405.0, Color = new Vector3(0.25f, 0.75f, 0.85f), Basis = "assumed" },
            new GeoSurfaceDef { Name = "Zwischenmittel unten",                DepthM = 409.0, Color = new Vector3(0.25f, 0.75f, 0.85f), Basis = "assumed" },
            new GeoSurfaceDef { Name = "Flozbasis (Hauptfloez unten)",        DepthM = 445.0, Color = new Vector3(0.80f, 0.30f, 0.20f), Basis = "assumed (published: seam about 60-70 m thick, 65 m here)" },
        };

        static Vector3 ClassColor(int cls) => cls switch {
            0 => new Vector3(0.55f, 0.45f, 0.30f),   // loess / topsoil
            1 => new Vector3(0.85f, 0.78f, 0.52f),   // sand / gravel
            2 => new Vector3(0.52f, 0.52f, 0.58f),   // clay / silt
            3 => new Vector3(0.10f, 0.09f, 0.08f),   // lignite
            _ => new Vector3(0.6f, 0.6f, 0.6f)
        };

        /// <summary>
        /// A vertical section (curtain) along the line <paramref name="a"/> to <paramref name="b"/>: for every sample the layers of the layer table between the
        /// terrain and <paramref name="maxDepthM"/> below the reference horizon, coloured by material class, so the seam, its parting and the fault step show in profile.
        /// </summary>
        public static SubsurfaceMesh BuildSection(DgmTileStore store, Vector2 a, Vector2 b, double stepM = 10.0, double maxDepthM = 480.0)
        {
            var mesh = new SubsurfaceMesh();
            if (store == null || store.Tiles == null) return mesh;
            double len = Vector2.Distance(a, b);
            int n = Math.Max(1, (int)Math.Ceiling(len / Math.Max(1.0, stepM)));
            var pos = new List<Vector3>(); var col = new List<Vector3>(); var idx = new List<uint>();
            double Wc(double v, double max) => Math.Clamp(v, 0.0, max - 1e-3);
            int bands = DgmTileStore.LayerTable.Count;
            for (int i = 0; i <= n; ++i) {
                float t = (float)i / n;
                double x = Wc(a.X + (b.X - a.X) * t, store.WidthMetres), y = Wc(a.Y + (b.Y - a.Y) * t, store.HeightMetres);
                double zref = store.LocalHorizonZRef(x, y), zt = store.SampleHeight(x, y);
                // every column holds every layer (a band the terrain has cut away has zero height), so band k always lies next to band k
                foreach (var l in DgmTileStore.LayerTable) {
                    double zTopL = Math.Min(zref - l.d0, zt);
                    double zBotL = Math.Min(zTopL, zref - Math.Min(l.d1, maxDepthM));
                    pos.Add(new Vector3((float)x, (float)y, (float)zTopL)); col.Add(ClassColor(l.cls));
                    pos.Add(new Vector3((float)x, (float)y, (float)zBotL)); col.Add(ClassColor(l.cls));
                }
            }
            for (int i = 0; i < n; ++i)
                for (int k = 0; k < bands; ++k) {
                    uint t0 = (uint)(i * bands * 2 + 2 * k), b0 = t0 + 1, t1 = t0 + (uint)(bands * 2), b1 = t1 + 1;
                    idx.Add(t0); idx.Add(b0); idx.Add(b1);
                    idx.Add(t0); idx.Add(b1); idx.Add(t1);
                }
            mesh.Positions = pos.ToArray(); mesh.Colors = col.ToArray(); mesh.Indices = idx.ToArray();
            return mesh;
        }

        /// <summary> Grid meshes of every surface in <paramref name="defs"/> over the whole store, <paramref name="stepM"/> metres between vertices (0 = about 200 cells per side) </summary>
        public static SubsurfaceMesh Build(DgmTileStore store, IReadOnlyList<GeoSurfaceDef> defs = null, double stepM = 0)
        {
            var mesh = new SubsurfaceMesh();
            if (store == null || store.Tiles == null) return mesh;
            defs ??= Defs;
            double w = store.WidthMetres, h = store.HeightMetres;
            if (stepM <= 0) stepM = Math.Max(25.0, Math.Max(w, h) / 200.0);
            int nx = Math.Max(2, (int)Math.Ceiling(w / stepM) + 1), ny = Math.Max(2, (int)Math.Ceiling(h / stepM) + 1);
            var pos = new List<Vector3>(); var col = new List<Vector3>(); var idx = new List<uint>();
            foreach (var d in defs) {
                uint b0 = (uint)pos.Count;
                for (int j = 0; j < ny; ++j) {
                    double y = h * j / (ny - 1);
                    for (int i = 0; i < nx; ++i) {
                        double x = w * i / (nx - 1);
                        pos.Add(new Vector3((float)x, (float)y, (float)(store.LocalHorizonZRef(x, y) - d.DepthM)));
                        col.Add(d.Color);
                    }
                }
                for (int j = 0; j + 1 < ny; ++j)
                    for (int i = 0; i + 1 < nx; ++i) {
                        uint a = b0 + (uint)(j * nx + i), b = a + 1, c = a + (uint)nx, e = c + 1;
                        idx.Add(a); idx.Add(b); idx.Add(e);
                        idx.Add(a); idx.Add(e); idx.Add(c);
                    }
            }
            mesh.Positions = pos.ToArray(); mesh.Colors = col.ToArray(); mesh.Indices = idx.ToArray();
            return mesh;
        }
    }
}
