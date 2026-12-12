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
    /// Lower Rhine lignite succession; they are not surveyed Hambach horizons. The surfaces follow the regional dip and the Erftsprung-style throw of
    /// <see cref="DgmTileStore.LocalHorizonZRef"/>, so the throw of the fault shows as a step.
    /// </summary>
    public static class GeologySurfaces
    {
        public static readonly GeoSurfaceDef[] Defs = {
            new GeoSurfaceDef { Name = "Basis Quartaer (Abraum-Deckschicht)", DepthM = 15.0,  Color = new Vector3(0.55f, 0.75f, 0.30f) },
            new GeoSurfaceDef { Name = "Flozdach (Hauptfloez oben)",          DepthM = 380.0, Color = new Vector3(0.95f, 0.70f, 0.10f) },
            new GeoSurfaceDef { Name = "Zwischenmittel oben",                 DepthM = 405.0, Color = new Vector3(0.25f, 0.75f, 0.85f) },
            new GeoSurfaceDef { Name = "Zwischenmittel unten",                DepthM = 409.0, Color = new Vector3(0.25f, 0.75f, 0.85f) },
            new GeoSurfaceDef { Name = "Flozbasis (Hauptfloez unten)",        DepthM = 445.0, Color = new Vector3(0.80f, 0.30f, 0.20f) },
        };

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
