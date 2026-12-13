using System;
using System.Collections.Generic;
using Cleavestone.Core.Geometry;
using Cleavestone.Core.Rules;
using g3;
using Godot;

namespace Cleavestone.Godot.Scripts;

public sealed class EnvironmentDresser
{
    private readonly Node3D _root;
    private readonly Node3D _staticRoot;
    private readonly Node3D _dynamicRoot;
    private readonly Node3D _surfaceScatterRoot;
    private readonly List<(Node3D Node, Vector3 BasePos, float Phase, float Speed)> _crystals = new();
    private readonly List<(MeshInstance3D Node, Vector3 BasePos, float Phase, float Speed, float Drift)> _motes = new();

    private string _staticKey = "";
    private string _beaconKey = "";
    private string _scatterKey = "";
    private float _clock;
    private static ArrayMesh? _bentTrunkMesh;
    private static readonly ArrayMesh?[] _mountainPeakMeshes = new ArrayMesh?[4];
    private static ArrayMesh? _screeRockMesh;

    private static ArrayMesh EnsureBentTrunkMesh()
    {
        if (_bentTrunkMesh != null)
            return _bentTrunkMesh;

        DMesh3 raw = MeshDeformationOps.CreateSubdividedBox(-0.11, 0.0, -0.11, 0.11, 0.68, 0.11, edgeVertices: 5);
        DMesh3 bent = MeshDeformationOps.DeformPillarLeanArap(raw, new g3.Vector3d(0.08, 0.0, 0.03), twistRadians: 0.14);
        _bentTrunkMesh = MeshConverter.ToGodotArrayMesh(bent);
        return _bentTrunkMesh;
    }

    private static ArrayMesh EnsureMountainPeakMesh(int variant)
    {
        int idx = Math.Clamp(variant, 0, _mountainPeakMeshes.Length - 1);
        if (_mountainPeakMeshes[idx] != null)
            return _mountainPeakMeshes[idx]!;

        DMesh3 rock = TerrainMeshOps.CreateFacetedRock(new g3.Vector3d(0, 0.45, 0), radius: 1.0, seed: 300 + idx * 37);
        MeshTransforms.Scale(rock, 1.15, 1.45, 1.05);
        _mountainPeakMeshes[idx] = MeshConverter.ToGodotArrayMesh(rock);
        return _mountainPeakMeshes[idx]!;
    }

    private static ArrayMesh EnsureScreeRockMesh()
    {
        if (_screeRockMesh != null)
            return _screeRockMesh;
        DMesh3 pebble = TerrainMeshOps.CreateFacetedRock(new g3.Vector3d(0, 0.08, 0), radius: 0.18, seed: 511);
        MeshTransforms.Scale(pebble, 1.25, 0.65, 1.10);
        _screeRockMesh = MeshConverter.ToGodotArrayMesh(pebble);
        return _screeRockMesh;
    }

    public EnvironmentDresser(Node3D parent)
    {
        _root = new Node3D { Name = "EnvironmentDiorama" };
        parent.AddChild(_root);

        _staticRoot = new Node3D { Name = "StaticVista" };
        _root.AddChild(_staticRoot);

        _dynamicRoot = new Node3D { Name = "DynamicProps" };
        _root.AddChild(_dynamicRoot);

        _surfaceScatterRoot = new Node3D { Name = "SurfaceMultiMeshScatter" };
        _root.AddChild(_surfaceScatterRoot);
    }

    public void Rebuild(GameState state)
    {
        TerrainWorld world = state.World;
        string sKey = $"{state.Preset}:{state.Seed}:{world.Width}:{world.Depth}";
        if (_staticKey != sKey)
        {
            _staticKey = sKey;
            RebuildStaticVista(state);
        }

        var intactStates = new List<bool>(world.BeaconCells.Count);
        foreach (var b in world.BeaconCells)
            intactStates.Add(state.IsBeaconIntact(b));
        string bKey = $"{sKey}:{string.Join(",", intactStates)}";
        if (_beaconKey != bKey)
        {
            _beaconKey = bKey;
            RebuildBeacons(state);
        }

        string scKey = $"{sKey}:{state.TerrainEditsCount}:{state.World.WaterLevel:F2}";
        if (_scatterKey != scKey)
        {
            _scatterKey = scKey;
            RebuildSurfaceScatter(state);
        }
    }

    public void Update(float dt)
    {
        _clock += dt;
        foreach (var (node, basePos, phase, speed) in _crystals)
        {
            node.Rotation = new Vector3(0f, _clock * speed + phase, 0f);
            node.Position = basePos + new Vector3(0f, MathF.Sin(_clock * 2.4f + phase) * 0.14f, 0f);
        }

        foreach (var (mote, basePos, phase, speed, drift) in _motes)
        {
            float y = basePos.Y + MathF.Sin(_clock * speed + phase) * 0.45f;
            float x = basePos.X + MathF.Cos(_clock * speed * 0.7f + phase) * drift;
            float z = basePos.Z + MathF.Sin(_clock * speed * 0.6f + phase * 1.3f) * drift;
            mote.Position = new Vector3(x, y, z);
        }
    }

    private void RebuildStaticVista(GameState state)
    {
        foreach (Node ch in _staticRoot.GetChildren())
            ch.QueueFree();
        _motes.Clear();

        TerrainWorld world = state.World;
        int w = world.Width;
        int d = world.Depth;
        bool snowy = state.Preset == ArenaPreset.FrozenCauseway;
        var rng = new Random(state.Seed ^ 0x5A17);

        // 1. Deep gorge floor & distant canyon mountain ring
        var canyonMat = ProceduralMaterials.CreateDistantCanyonMaterial(snowy);
        var abyssMat = new StandardMaterial3D
        {
            AlbedoColor = snowy ? new Color(0.11f, 0.16f, 0.24f) : new Color(0.06f, 0.08f, 0.11f),
            Roughness = 0.95f
        };

        var floor = new MeshInstance3D
        {
            Mesh = new BoxMesh { Size = new Vector3(w + 220f, 1.0f, d + 220f) },
            Position = new Vector3(w * 0.5f, -5.6f, d * 0.5f),
            MaterialOverride = abyssMat,
            CastShadow = GeometryInstance3D.ShadowCastingSetting.Off
        };
        _staticRoot.AddChild(floor);

        // Sculpted procedural geometry3Sharp mountain peaks surrounding the battlefield
        float cx = w * 0.5f;
        float cz = d * 0.5f;
        int ridgeCount = w > 36 ? 44 : 32;
        for (int i = 0; i < ridgeCount; i++)
        {
            float angle = (i / (float)ridgeCount) * MathF.PI * 2f + (float)(rng.NextDouble() - 0.5) * 0.10f;
            float dist = Math.Max(w, d) * 0.74f + rng.Next(12, 42);
            float mx = cx + MathF.Cos(angle) * dist;
            float mz = cz + MathF.Sin(angle) * dist;
            float bw = rng.Next(8, 20);
            float bd = rng.Next(8, 20);
            float bh = rng.Next(9, 26);

            var ridge = new MeshInstance3D
            {
                Mesh = EnsureMountainPeakMesh(i % 4),
                Position = new Vector3(mx, -5.8f, mz),
                RotationDegrees = new Vector3(0f, (float)rng.NextDouble() * 360f, 0f),
                Scale = new Vector3(bw, bh * 0.65f, bd),
                MaterialOverride = canyonMat,
                CastShadow = GeometryInstance3D.ShadowCastingSetting.Off
            };
            _staticRoot.AddChild(ridge);

            if (i % 2 == 0)
            {
                _staticRoot.AddChild(new MeshInstance3D
                {
                    Mesh = EnsureMountainPeakMesh((i + 1) % 4),
                    Position = new Vector3(mx + rng.Next(-4, 5), -5.8f, mz + rng.Next(-4, 5)),
                    RotationDegrees = new Vector3(0f, (float)rng.NextDouble() * 360f, 0f),
                    Scale = new Vector3(bw * 0.65f, bh * 0.92f, bd * 0.65f),
                    MaterialOverride = canyonMat,
                    CastShadow = GeometryInstance3D.ShadowCastingSetting.Off
                });
            }
        }

        // 2. Stylized Alpine Pines & Boulders strictly on outer Bedrock walls (X=0.5/W-0.5 or Z=0.5/D-0.5)
        var trunkMat = new StandardMaterial3D { AlbedoColor = new Color(0.28f, 0.17f, 0.10f), Roughness = 0.88f };
        var foliageMat = new StandardMaterial3D
        {
            AlbedoColor = snowy ? new Color(0.24f, 0.42f, 0.40f) : new Color(0.14f, 0.34f, 0.18f),
            Roughness = 0.84f
        };
        var snowCapMat = new StandardMaterial3D { AlbedoColor = new Color(0.88f, 0.94f, 0.99f), Roughness = 0.72f };

        for (int p = 3; p < Math.Max(w, d) - 3; p += 5)
        {
            TryPlacePerimeterProp(world, p + 0.5, 0.5, rng, trunkMat, foliageMat, snowy ? snowCapMat : null);
            TryPlacePerimeterProp(world, p + 0.5, d - 0.5, rng, trunkMat, foliageMat, snowy ? snowCapMat : null);
            TryPlacePerimeterProp(world, 0.5, p + 0.5, rng, trunkMat, foliageMat, snowy ? snowCapMat : null);
            TryPlacePerimeterProp(world, w - 0.5, p + 0.5, rng, trunkMat, foliageMat, snowy ? snowCapMat : null);
        }

        // 3. Iron Braziers with animated flickering flame shaders on key corners & Citadel archway
        var brazierPositions = new List<Vector3>();
        foreach (var (bx, bz) in new[] { (0.5, 0.5), (w - 0.5, 0.5), (0.5, d - 0.5), (w - 0.5, d - 0.5) })
        {
            if (world.TryGetTopSolidSurface(bx, bz, out var bh))
                brazierPositions.Add(new Vector3((float)bx, (float)bh.Y, (float)bz));
        }

        if (state.Preset == ArenaPreset.IronAqueductCitadel)
        {
            foreach (var (ax, az) in new[] { (46.5, 25.5), (46.5, 33.5), (15.0, 26.0), (15.0, 31.0) })
            {
                if (world.TryGetTopSolidSurface(ax, az, out var ah) && ah.Material == MaterialKind.Stone)
                    brazierPositions.Add(new Vector3((float)ax, (float)ah.Y, (float)az));
            }
        }

        var ironMat = new StandardMaterial3D { AlbedoColor = new Color(0.16f, 0.17f, 0.20f), Metallic = 0.75f, Roughness = 0.38f };
        var flameMat = ProceduralMaterials.CreateFlameMaterial();
        foreach (var bp in brazierPositions)
        {
            var brazier = new Node3D { Position = bp };
            brazier.AddChild(new MeshInstance3D
            {
                Mesh = new CylinderMesh { TopRadius = 0.30f, BottomRadius = 0.18f, Height = 0.36f, RadialSegments = 8 },
                Position = new Vector3(0, 0.18f, 0),
                MaterialOverride = ironMat
            });
            brazier.AddChild(new MeshInstance3D
            {
                Mesh = new CylinderMesh { TopRadius = 0.02f, BottomRadius = 0.22f, Height = 0.65f, RadialSegments = 8 },
                Position = new Vector3(0, 0.58f, 0),
                MaterialOverride = flameMat,
                CastShadow = GeometryInstance3D.ShadowCastingSetting.Off
            });
            _staticRoot.AddChild(brazier);
        }

        // 4. Ambient Drifting Motes (Snowflakes / Sunlit Dust / Warm Embers)
        Color moteCol = state.Preset switch
        {
            ArenaPreset.FrozenCauseway => new Color(0.88f, 0.96f, 1.0f),
            ArenaPreset.SunkenSpire or ArenaPreset.IronAqueductCitadel => new Color(1.0f, 0.68f, 0.24f),
            _ => new Color(1.0f, 0.92f, 0.56f)
        };
        var moteMat = new StandardMaterial3D
        {
            ShadingMode = BaseMaterial3D.ShadingModeEnum.Unshaded,
            AlbedoColor = moteCol,
            EmissionEnabled = true,
            Emission = moteCol,
            EmissionEnergyMultiplier = 2.0f
        };
        int moteCount = w > 36 ? 48 : 28;
        var moteBox = new BoxMesh { Size = new Vector3(0.07f, 0.07f, 0.07f) };
        for (int i = 0; i < moteCount; i++)
        {
            float mx = 2f + (float)rng.NextDouble() * (w - 4f);
            float mz = 2f + (float)rng.NextDouble() * (d - 4f);
            float my = 0.8f + (float)rng.NextDouble() * 4.5f;
            var basePos = new Vector3(mx, my, mz);
            var mi = new MeshInstance3D
            {
                Mesh = moteBox,
                Position = basePos,
                MaterialOverride = moteMat,
                CastShadow = GeometryInstance3D.ShadowCastingSetting.Off
            };
            _staticRoot.AddChild(mi);
            _motes.Add((mi, basePos, (float)rng.NextDouble() * 6.28f, 0.8f + (float)rng.NextDouble() * 0.9f, 0.6f + (float)rng.NextDouble() * 1.1f));
        }
    }

    private void TryPlacePerimeterProp(
        TerrainWorld world,
        double wx,
        double wz,
        Random rng,
        StandardMaterial3D trunkMat,
        StandardMaterial3D foliageMat,
        StandardMaterial3D? snowMat)
    {
        if (wx < 0.2 || wx > world.Width - 0.2 || wz < 0.2 || wz > world.Depth - 0.2)
            return;
        if (!world.TryGetTopSolidSurface(wx, wz, out var hit))
            return;
        if (hit.Material != MaterialKind.Bedrock || hit.Y < 0.55)
            return;
        if (rng.NextDouble() > 0.58)
            return;

        float scale = 0.78f + (float)rng.NextDouble() * 0.45f;
        var tree = new Node3D
        {
            Position = new Vector3((float)wx, (float)hit.Y, (float)wz),
            RotationDegrees = new Vector3(0f, (float)(rng.NextDouble() * 360.0), 0f),
            Scale = new Vector3(scale, scale, scale)
        };
        tree.AddChild(new MeshInstance3D
        {
            Mesh = EnsureBentTrunkMesh(),
            Position = Vector3.Zero,
            MaterialOverride = trunkMat
        });
        tree.AddChild(new MeshInstance3D
        {
            Mesh = new CylinderMesh { TopRadius = 0.04f, BottomRadius = 0.62f, Height = 0.95f, RadialSegments = 7 },
            Position = new Vector3(0.06f, 0.95f, 0.02f),
            MaterialOverride = foliageMat
        });
        tree.AddChild(new MeshInstance3D
        {
            Mesh = new CylinderMesh { TopRadius = 0.02f, BottomRadius = 0.44f, Height = 0.85f, RadialSegments = 7 },
            Position = new Vector3(0.08f, 1.50f, 0.03f),
            MaterialOverride = snowMat ?? foliageMat
        });
        _staticRoot.AddChild(tree);
    }

    private void RebuildBeacons(GameState state)
    {
        foreach (Node ch in _dynamicRoot.GetChildren())
            ch.QueueFree();
        _crystals.Clear();

        var crystalMat = new StandardMaterial3D
        {
            AlbedoColor = new Color(0.32f, 0.92f, 1.0f),
            EmissionEnabled = true,
            Emission = new Color(0.22f, 0.86f, 1.0f),
            EmissionEnergyMultiplier = 2.8f,
            Metallic = 0.2f,
            Roughness = 0.15f
        };
        var beamMat = new StandardMaterial3D
        {
            ShadingMode = BaseMaterial3D.ShadingModeEnum.Unshaded,
            AlbedoColor = new Color(0.28f, 0.90f, 1.0f, 0.16f),
            Transparency = BaseMaterial3D.TransparencyEnum.Alpha,
            CullMode = BaseMaterial3D.CullModeEnum.Disabled
        };

        int idx = 0;
        foreach (var bCell in state.World.BeaconCells)
        {
            if (!state.IsBeaconIntact(bCell) ||
                !state.World.TryGetTopSolidSurface(bCell.X + 0.5, bCell.Z + 0.5, out var hit))
                continue;

            Vector3 basePos = new(bCell.X + 0.5f, (float)hit.Y + 0.72f, bCell.Z + 0.5f);
            var crystal = new MeshInstance3D
            {
                Mesh = new SphereMesh { Radius = 0.36f, Height = 0.72f, RadialSegments = 4, Rings = 2 },
                Scale = new Vector3(0.85f, 1.45f, 0.85f),
                Position = basePos,
                MaterialOverride = crystalMat,
                CastShadow = GeometryInstance3D.ShadowCastingSetting.Off
            };
            _dynamicRoot.AddChild(crystal);
            _crystals.Add((crystal, basePos, idx * 1.4f, 1.8f));

            _dynamicRoot.AddChild(new MeshInstance3D
            {
                Mesh = new CylinderMesh { TopRadius = 0.14f, BottomRadius = 0.32f, Height = 4.2f, RadialSegments = 10 },
                Position = basePos + new Vector3(0f, 1.8f, 0f),
                MaterialOverride = beamMat,
                CastShadow = GeometryInstance3D.ShadowCastingSetting.Off
            });
            idx++;
        }
    }

    private void RebuildSurfaceScatter(GameState state)
    {
        foreach (Node ch in _surfaceScatterRoot.GetChildren())
            ch.QueueFree();

        TerrainWorld world = state.World;
        bool snowy = state.Preset == ArenaPreset.FrozenCauseway;
        var rng = new Random(state.Seed ^ 0x1357);

        var screeTransforms = new List<Transform3D>();
        var tuftTransforms = new List<Transform3D>();

        for (int gx = 1; gx < world.Width - 1; gx++)
        {
            for (int gz = 1; gz < world.Depth - 1; gz++)
            {
                if (!world.TryGetTopSolidSurface(gx + 0.5, gz + 0.5, out var hit))
                    continue;
                if (hit.Normal.y < 0.78 || hit.Material == MaterialKind.Bedrock || hit.Material == MaterialKind.Ice)
                    continue;

                double waterDepth = world.GetWaterDepthAboveSurface(gx + 0.5, gz + 0.5, hit.Y);
                if (waterDepth > 0.08)
                    continue;

                if ((hit.Material is MaterialKind.Stone or MaterialKind.Earth) && rng.NextDouble() < 0.24)
                {
                    float ox = (float)(rng.NextDouble() * 0.65 - 0.325);
                    float oz = (float)(rng.NextDouble() * 0.65 - 0.325);
                    if (Math.Abs(ox) < 0.14f && Math.Abs(oz) < 0.14f) ox = 0.32f;
                    var pos = new Vector3(gx + 0.5f + ox, (float)hit.Y, gz + 0.5f + oz);
                    var basis = new Basis(Vector3.Up, (float)(rng.NextDouble() * Math.PI * 2.0))
                        .Scaled(Vector3.One * (0.70f + (float)rng.NextDouble() * 0.65f));
                    screeTransforms.Add(new Transform3D(basis, pos));
                }

                if (hit.Material == MaterialKind.Earth && hit.Y > world.WaterLevel + 0.05 && hit.Y < world.WaterLevel + 1.2 && rng.NextDouble() < 0.30)
                {
                    float ox = (float)(rng.NextDouble() * 0.62 - 0.31);
                    float oz = (float)(rng.NextDouble() * 0.62 - 0.31);
                    if (Math.Abs(ox) < 0.12f && Math.Abs(oz) < 0.12f) oz = 0.30f;
                    var pos = new Vector3(gx + 0.5f + ox, (float)hit.Y + 0.14f, gz + 0.5f + oz);
                    var basis = new Basis(Vector3.Up, (float)(rng.NextDouble() * Math.PI * 2.0))
                        .Scaled(new Vector3(0.8f, 0.7f + (float)rng.NextDouble() * 0.8f, 0.8f));
                    tuftTransforms.Add(new Transform3D(basis, pos));
                }
            }
        }

        if (screeTransforms.Count > 0)
        {
            var mm = new MultiMesh
            {
                Mesh = EnsureScreeRockMesh(),
                TransformFormat = MultiMesh.TransformFormatEnum.Transform3D,
                InstanceCount = screeTransforms.Count
            };
            for (int i = 0; i < screeTransforms.Count; i++)
                mm.SetInstanceTransform(i, screeTransforms[i]);
            _surfaceScatterRoot.AddChild(new MultiMeshInstance3D
            {
                Name = "ScreeMultiMesh",
                Multimesh = mm,
                MaterialOverride = new StandardMaterial3D
                {
                    AlbedoColor = snowy ? new Color(0.42f, 0.46f, 0.52f) : new Color(0.36f, 0.37f, 0.40f),
                    Roughness = 0.82f
                },
                CastShadow = GeometryInstance3D.ShadowCastingSetting.On
            });
        }

        if (tuftTransforms.Count > 0)
        {
            var bladeMesh = new BoxMesh { Size = new Vector3(0.08f, 0.32f, 0.08f) };
            var mm = new MultiMesh
            {
                Mesh = bladeMesh,
                TransformFormat = MultiMesh.TransformFormatEnum.Transform3D,
                InstanceCount = tuftTransforms.Count
            };
            for (int i = 0; i < tuftTransforms.Count; i++)
                mm.SetInstanceTransform(i, tuftTransforms[i]);
            _surfaceScatterRoot.AddChild(new MultiMeshInstance3D
            {
                Name = "ReedTuftMultiMesh",
                Multimesh = mm,
                MaterialOverride = new StandardMaterial3D
                {
                    AlbedoColor = snowy ? new Color(0.45f, 0.52f, 0.46f) : new Color(0.22f, 0.42f, 0.18f),
                    Roughness = 0.78f
                },
                CastShadow = GeometryInstance3D.ShadowCastingSetting.Off
            });
        }
    }
}
