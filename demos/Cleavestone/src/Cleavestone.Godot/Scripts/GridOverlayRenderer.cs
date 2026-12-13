using System;
using System.Collections.Generic;
using Cleavestone.Core.Geometry;
using Cleavestone.Core.Rules;
using Godot;

namespace Cleavestone.Godot.Scripts;

public static class GridOverlayRenderer
{
    public static ArrayMesh BuildSurfaceGridMesh(GameState state)
    {
        TerrainWorld world = state.World;
        var mesh = new ArrayMesh();
        var verts = new List<Vector3>(8000);
        var colors = new List<Color>(8000);

        Color gridColor = new(0.95f, 0.96f, 0.98f, 0.13f);
        Color exitColor = new(0.18f, 0.95f, 0.45f, 0.90f);
        Color beaconColor = new(1.0f, 0.80f, 0.15f, 0.95f);
        Color drainColor = new(0.25f, 0.85f, 1.0f, 0.75f);
        Color triggerColor = new(0.20f, 0.95f, 1.0f, 0.95f);

        int maxX = world.Width - 1;
        int maxZ = world.Depth - 1;
        double segStep = world.Width > 36 ? 1.0 : 0.5;
        int stepsZ = (int)Math.Floor(maxZ / segStep);
        int stepsX = (int)Math.Floor(maxX / segStep);
        int startStep = (int)Math.Ceiling(1.0 / segStep);

        for (int gx = 1; gx <= maxX; gx++)
        {
            for (int sz = startStep; sz < stepsZ; sz++)
            {
                AddTerrainSegment(world, gx, sz * segStep, gx, (sz + 1) * segStep, gridColor, verts, colors);
            }
        }

        for (int gz = 1; gz <= maxZ; gz++)
        {
            for (int sx = startStep; sx < stepsX; sx++)
            {
                AddTerrainSegment(world, sx * segStep, gz, (sx + 1) * segStep, gz, gridColor, verts, colors);
            }
        }

        if (state.Objective == MissionObjective.EliminateOrExtract)
        {
            var ez = world.ExitZone;
            for (int gx = ez.MinX; gx <= ez.MaxX; gx++)
            {
                for (int gz = ez.MinZ; gz <= ez.MaxZ; gz++)
                {
                    AddCellBox(world, gx, gz, exitColor, verts, colors, 0.05);
                }
            }
        }
        else if (state.Objective is MissionObjective.DestroyStoneBeacons or MissionObjective.SiegeCitadel)
        {
            foreach (var b in world.BeaconCells)
            {
                AddCellBox(world, b.X, b.Z, beaconColor, verts, colors, 0.07);
            }
        }

        if (!world.AqueductBreached)
        {
            foreach (var tr in world.AqueductTriggerCells)
            {
                AddCellBox(world, tr.X, tr.Z, triggerColor, verts, colors, 0.08);
            }
        }

        foreach (var (dx, dz) in world.DrainCells)
        {
            AddCellBox(world, dx, dz, drainColor, verts, colors, 0.04);
        }

        if (verts.Count == 0)
            return mesh;

        var arrays = new global::Godot.Collections.Array();
        arrays.Resize((int)Mesh.ArrayType.Max);
        arrays[(int)Mesh.ArrayType.Vertex] = verts.ToArray();
        arrays[(int)Mesh.ArrayType.Color] = colors.ToArray();
        mesh.AddSurfaceFromArrays(Mesh.PrimitiveType.Lines, arrays);
        return mesh;
    }

    private static void AddCellBox(
        TerrainWorld world,
        int gx,
        int gz,
        Color color,
        List<Vector3> verts,
        List<Color> colors,
        double lift)
    {
        double x0 = gx + 0.08;
        double x1 = gx + 0.92;
        double z0 = gz + 0.08;
        double z1 = gz + 0.92;
        AddTerrainSegment(world, x0, z0, x1, z0, color, verts, colors, lift);
        AddTerrainSegment(world, x1, z0, x1, z1, color, verts, colors, lift);
        AddTerrainSegment(world, x1, z1, x0, z1, color, verts, colors, lift);
        AddTerrainSegment(world, x0, z1, x0, z0, color, verts, colors, lift);
    }

    private static void AddTerrainSegment(
        TerrainWorld world,
        double x0, double z0,
        double x1, double z1,
        Color color,
        List<Vector3> verts,
        List<Color> colors,
        double lift = 0.025)
    {
        if (!world.TryGetTopSolidSurface(x0, z0, out var h0) ||
            !world.TryGetTopSolidSurface(x1, z1, out var h1))
            return;

        if (Math.Abs(h0.Y - h1.Y) > 0.55)
            return;

        verts.Add(new Vector3((float)x0, (float)(h0.Y + lift), (float)z0));
        verts.Add(new Vector3((float)x1, (float)(h1.Y + lift), (float)z1));
        colors.Add(color);
        colors.Add(color);
    }
}
