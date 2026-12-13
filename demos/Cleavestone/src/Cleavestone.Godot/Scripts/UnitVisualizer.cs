using System;
using System.Collections.Generic;
using Cleavestone.Core.Geometry;
using Cleavestone.Core.Rules;
using g3;
using Godot;

namespace Cleavestone.Godot.Scripts;

public sealed class UnitVisualizer
{
    private readonly Node3D _root;
    private readonly Dictionary<string, Node3D> _unitNodes = new();
    private readonly Dictionary<string, Queue<Vector3>> _moveQueues = new();
    private readonly MeshInstance3D _reachableNode;
    private readonly MeshInstance3D _losLinesNode;
    private readonly MeshInstance3D _intentLinesNode;
    private readonly MeshInstance3D _hoverPathNode;
    private readonly Label3D _hoverTipLabel;
    private float _clock;

    private static ArrayMesh? _colossusArmoredMesh;
    private static ArrayMesh? _colossusStaggeredMesh;
    private static StandardMaterial3D? _colossusArmoredMat;
    private static StandardMaterial3D? _colossusStaggeredMat;
    private static ArrayMesh? _heroCuirassMesh;
    private static UvAtlasBundle? _heroCuirassAtlas;
    private static readonly Dictionary<UnitArchetype, StandardMaterial3D> _heroArmorMats = new();

    private static (ArrayMesh Mesh, StandardMaterial3D Material) EnsureHeroCuirassAsset(
        UnitArchetype archetype,
        Color primary,
        Color armor,
        Color accent)
    {
        if (_heroCuirassMesh == null || _heroCuirassAtlas == null)
        {
            DMesh3 rest = MeshDeformationOps.CreateSubdividedBox(-0.22, 0.67, -0.155, 0.22, 1.02, 0.155, edgeVertices: 5);
            _heroCuirassAtlas = MeshDeformationOps.BuildUvAtlas(rest, MaterialKind.Stone, "HeroCuirass:UvAtlas");
            DMesh3 tapered = MeshDeformationOps.DeformPillarLeanArap(rest, new g3.Vector3d(0.0, 0.0, -0.02), twistRadians: 0.0);
            DMesh3 atlasMesh = MeshDeformationOps.ApplyPositionsToAtlas(tapered, _heroCuirassAtlas);
            _heroCuirassMesh = MeshConverter.ToGodotArrayMeshWithAtlasUvs(atlasMesh, _heroCuirassAtlas.Uvs);
        }

        if (!_heroArmorMats.TryGetValue(archetype, out var mat))
        {
            mat = ProceduralAtlasBaker.BakeCharacterArmorAtlas(_heroCuirassAtlas, primary, armor, accent);
            _heroArmorMats[archetype] = mat;
        }
        return (_heroCuirassMesh, mat);
    }

    private static void EnsureColossusAssets()
    {
        if (_colossusArmoredMesh != null)
            return;

        DMesh3 restTorso = MeshDeformationOps.CreateSubdividedBox(-0.48, 0.72, -0.36, 0.48, 1.78, 0.36, edgeVertices: 7);
        UvAtlasBundle restAtlas = MeshDeformationOps.BuildUvAtlas(restTorso, MaterialKind.Stone, "ColossusInit:UvAtlas");
        DMesh3 armoredDef = MeshDeformationOps.DeformPillarLeanArap(restTorso, new g3.Vector3d(0.0, 0.0, -0.06), twistRadians: 0.08);
        DMesh3 staggeredDef = MeshDeformationOps.DeformPillarLeanArap(restTorso, new g3.Vector3d(0.0, -0.18, 0.34), twistRadians: 0.24);

        DMesh3 armoredAtlasMesh = MeshDeformationOps.ApplyPositionsToAtlas(armoredDef, restAtlas);
        DMesh3 staggeredAtlasMesh = MeshDeformationOps.ApplyPositionsToAtlas(staggeredDef, restAtlas);

        _colossusArmoredMesh = MeshConverter.ToGodotArrayMeshWithAtlasUvs(armoredAtlasMesh, restAtlas.Uvs);
        _colossusStaggeredMesh = MeshConverter.ToGodotArrayMeshWithAtlasUvs(staggeredAtlasMesh, restAtlas.Uvs);
        _colossusArmoredMat = ProceduralAtlasBaker.BakeColossusRuneAtlas(restAtlas, staggered: false);
        _colossusStaggeredMat = ProceduralAtlasBaker.BakeColossusRuneAtlas(restAtlas, staggered: true);
    }

    public UnitVisualizer(Node3D parent)
    {
        _root = new Node3D { Name = "UnitsAndHighlights" };
        parent.AddChild(_root);

        _reachableNode = CreateUnshadedMesh("ReachableHighlights", new StandardMaterial3D
        {
            ShadingMode = BaseMaterial3D.ShadingModeEnum.Unshaded,
            AlbedoColor = new Color(0.18f, 0.85f, 0.92f, 0.30f),
            Transparency = BaseMaterial3D.TransparencyEnum.Alpha,
            CullMode = BaseMaterial3D.CullModeEnum.Disabled
        });

        _losLinesNode = CreateUnshadedMesh("LosLines", new StandardMaterial3D
        {
            ShadingMode = BaseMaterial3D.ShadingModeEnum.Unshaded,
            VertexColorUseAsAlbedo = true,
            Transparency = BaseMaterial3D.TransparencyEnum.Alpha
        });

        _intentLinesNode = CreateUnshadedMesh("EnemyIntentTelegraphs", new StandardMaterial3D
        {
            ShadingMode = BaseMaterial3D.ShadingModeEnum.Unshaded,
            VertexColorUseAsAlbedo = true,
            Transparency = BaseMaterial3D.TransparencyEnum.Alpha
        });

        _hoverPathNode = CreateUnshadedMesh("HoverMovePath", new StandardMaterial3D
        {
            ShadingMode = BaseMaterial3D.ShadingModeEnum.Unshaded,
            AlbedoColor = new Color(0.25f, 1.0f, 0.95f, 0.95f)
        });

        _hoverTipLabel = new Label3D
        {
            Name = "HoverDamageTip",
            Billboard = BaseMaterial3D.BillboardModeEnum.Enabled,
            FontSize = 26,
            PixelSize = 0.0085f,
            OutlineSize = 9,
            Modulate = new Color(1.0f, 0.92f, 0.45f),
            OutlineModulate = new Color(0.05f, 0.06f, 0.08f),
            Visible = false
        };
        _root.AddChild(_hoverTipLabel);
    }

    private MeshInstance3D CreateUnshadedMesh(string name, Material mat)
    {
        var mi = new MeshInstance3D
        {
            Name = name,
            MaterialOverride = mat,
            CastShadow = GeometryInstance3D.ShadowCastingSetting.Off
        };
        _root.AddChild(mi);
        return mi;
    }

    public void Sync(
        GameState state,
        bool showReachable,
        bool showLosLines,
        GridCoord? hoveredCell = null,
        VerbMode activeMode = VerbMode.Move,
        bool instantSnap = false)
    {
        var activeIds = new HashSet<string>();

        foreach (var unit in state.Units)
        {
            if (!unit.IsAlive)
                continue;

            activeIds.Add(unit.Id);
            Vector3 targetPos = new(unit.Position.X + 0.5f, (float)unit.WorldY, unit.Position.Z + 0.5f);
            if (!_unitNodes.TryGetValue(unit.Id, out Node3D? node))
            {
                node = CreateUnitNode(unit);
                _root.AddChild(node);
                _unitNodes[unit.Id] = node;
                node.Position = targetPos;
            }
            else if (instantSnap || !_moveQueues.TryGetValue(unit.Id, out var q) || q.Count == 0)
            {
                node.Position = targetPos;
            }

            var ring = node.GetNode<MeshInstance3D>("SelectionRing");
            ring.Visible = unit.Id == state.SelectedUnitId;

            if (node.HasNode("OverwatchRing"))
            {
                node.GetNode<MeshInstance3D>("OverwatchRing").Visible = unit.IsOverwatch;
            }
            if (node.HasNode("HpBarFill"))
            {
                float ratio = Math.Clamp((float)unit.Hp / Math.Max(1, unit.MaxHp), 0f, 1f);
                float barWidth = unit.Archetype == UnitArchetype.Colossus ? 1.16f : 0.72f;
                var fill = node.GetNode<MeshInstance3D>("HpBarFill");
                fill.Scale = new Vector3(Math.Max(0.01f, ratio), 1f, 1f);
                fill.Position = new Vector3(-barWidth * 0.5f * (1f - ratio), fill.Position.Y, fill.Position.Z);
            }
            if (node.HasNode("ColossusTorso"))
            {
                EnsureColossusAssets();
                var torso = node.GetNode<MeshInstance3D>("ColossusTorso");
                torso.Mesh = unit.IsStaggered ? _colossusStaggeredMesh : _colossusArmoredMesh;
                torso.MaterialOverride = unit.IsStaggered ? _colossusStaggeredMat : _colossusArmoredMat;
            }
            if (node.HasNode("ColossusCore"))
            {
                var core = node.GetNode<MeshInstance3D>("ColossusCore");
                if (core.MaterialOverride is StandardMaterial3D cMat)
                {
                    cMat.Emission = unit.IsStaggered ? new Color(0.22f, 0.72f, 0.95f) : new Color(0.95f, 0.58f, 0.12f);
                    cMat.EmissionEnergyMultiplier = unit.IsStaggered ? 1.65f : 1.30f;
                }
            }

            var label = node.GetNode<Label3D>("StatusLabel");
            string tags = "";
            if (unit.IsWet) tags += " [WET]";
            if (unit.IsOnFire) tags += " [FIRE]";
            if (unit.IsStunned) tags += " [STUN]";
            if (unit.IsOverwatch) tags += " [OW]";
            if (unit.IsStaggered) tags += " [STAGGER]";

            string archTag = unit.Team == Team.Enemy ? $" [{ShortArch(unit.Archetype)}]" : "";
            label.Text = unit.Team == Team.Player
                ? $"{unit.Name} {unit.Hp}/{unit.MaxHp} ({unit.Ap}AP){tags}"
                : $"{unit.Name}{archTag} {unit.Hp}/{unit.MaxHp}{tags}";
        }

        var toRemove = new List<string>();
        foreach (var kv in _unitNodes)
        {
            if (!activeIds.Contains(kv.Key))
            {
                kv.Value.QueueFree();
                toRemove.Add(kv.Key);
            }
        }
        foreach (string id in toRemove)
        {
            _unitNodes.Remove(id);
            _moveQueues.Remove(id);
        }

        Unit? selected = state.GetUnit(state.SelectedUnitId);
        Dictionary<GridCoord, (int ApCost, List<GridCoord> Path)>? reachable = null;
        if (showReachable && selected != null && selected.IsAlive && selected.Team == Team.Player)
        {
            var reachableNodes = state.ComputeReachableNodes(selected);
            reachable = new Dictionary<GridCoord, (int ApCost, List<GridCoord> Path)>();
            foreach (var kv in reachableNodes)
            {
                if (!reachable.TryGetValue(kv.Key.Coord, out var ex) || kv.Value.ApCost < ex.ApCost)
                    reachable[kv.Key.Coord] = (kv.Value.ApCost, kv.Value.Path.ConvertAll(n => n.Coord));
            }
            _reachableNode.Mesh = BuildReachableNodesMesh(state.World, reachableNodes.Keys);
        }
        else
        {
            _reachableNode.Mesh = null;
        }

        _losLinesNode.Mesh = showLosLines && selected != null && selected.IsAlive
            ? BuildLosMesh(state, selected)
            : null;

        _intentLinesNode.Mesh = BuildIntentTelegraphMesh(state);
        UpdateHoverDiagnostics(state, selected, reachable, hoveredCell, activeMode);
    }

    public void EnqueuePath(string unitId, IReadOnlyList<GridCoord> path, IReadOnlyList<double> heights)
    {
        if (!_moveQueues.TryGetValue(unitId, out var q))
        {
            q = new Queue<Vector3>();
            _moveQueues[unitId] = q;
        }
        for (int i = 0; i < path.Count; i++)
        {
            double y = i < heights.Count ? heights[i] : 0.0;
            q.Enqueue(new Vector3(path[i].X + 0.5f, (float)y, path[i].Z + 0.5f));
        }
    }

    public void EnqueueStep(string unitId, GridCoord to, double y)
    {
        if (!_moveQueues.TryGetValue(unitId, out var q))
        {
            q = new Queue<Vector3>();
            _moveQueues[unitId] = q;
        }
        q.Enqueue(new Vector3(to.X + 0.5f, (float)y, to.Z + 0.5f));
    }

    public void ClearAnimations() => _moveQueues.Clear();

    public void UpdateMovement(float dt)
    {
        _clock += dt;
        foreach (var node in _unitNodes.Values)
        {
            if (node.HasNode("OrbitGroup"))
                node.GetNode<Node3D>("OrbitGroup").Rotation = new Vector3(0f, _clock * 1.45f, 0f);
            if (node.HasNode("SelectionRing"))
            {
                var ring = node.GetNode<MeshInstance3D>("SelectionRing");
                if (ring.Visible)
                {
                    float s = 1.0f + 0.08f * MathF.Sin(_clock * 4.5f);
                    ring.Scale = new Vector3(s, 1f, s);
                }
            }
        }

        float speed = 9.5f;
        foreach (var kv in _moveQueues)
        {
            if (kv.Value.Count == 0 || !_unitNodes.TryGetValue(kv.Key, out var node))
                continue;

            Vector3 target = kv.Value.Peek();
            Vector3 diff = target - node.Position;
            float dist = diff.Length();
            float step = speed * dt;
            if (dist <= step)
            {
                node.Position = target;
                kv.Value.Dequeue();
            }
            else
            {
                node.Position += (diff / dist) * step;
            }
        }
    }

    private void UpdateHoverDiagnostics(
        GameState state,
        Unit? selected,
        Dictionary<GridCoord, (int ApCost, List<GridCoord> Path)>? reachable,
        GridCoord? hoveredCell,
        VerbMode activeMode)
    {
        _hoverPathNode.Mesh = null;
        _hoverTipLabel.Visible = false;

        if (selected == null || !selected.IsAlive || hoveredCell == null)
            return;

        GridCoord cell = hoveredCell.Value;

        if (activeMode == VerbMode.Move && reachable != null && reachable.TryGetValue(cell, out var step))
        {
            var mesh = new ArrayMesh();
            var verts = new List<Vector3>();
            double endY = state.World.TryGetTopSolidSurface(cell.X + 0.5, cell.Z + 0.5, out var eh) ? eh.Y : selected.WorldY;
            bool tryGeodesic = Math.Abs(endY - selected.WorldY) > 0.25 && step.Path.Count >= 2;
            if (tryGeodesic)
            {
                var geoPts = TerrainAnalysis.ComputeSurfaceGeodesicPolyline(
                    state.World.SolidTerrain,
                    new g3.Vector3d(selected.Position.X + 0.5, selected.WorldY, selected.Position.Z + 0.5),
                    new g3.Vector3d(cell.X + 0.5, endY, cell.Z + 0.5),
                    state.World.Log);
                for (int i = 0; i < geoPts.Count - 1; i++)
                {
                    verts.Add(new Vector3((float)geoPts[i].x, (float)geoPts[i].y + 0.14f, (float)geoPts[i].z));
                    verts.Add(new Vector3((float)geoPts[i + 1].x, (float)geoPts[i + 1].y + 0.14f, (float)geoPts[i + 1].z));
                }
            }
            if (verts.Count == 0)
            {
                Vector3 prev = new(selected.Position.X + 0.5f, (float)selected.WorldY + 0.14f, selected.Position.Z + 0.5f);
                foreach (var p in step.Path)
                {
                    double py = state.World.TryGetTopSolidSurface(p.X + 0.5, p.Z + 0.5, out var h) ? h.Y : selected.WorldY;
                    Vector3 next = new(p.X + 0.5f, (float)py + 0.14f, p.Z + 0.5f);
                    verts.Add(prev);
                    verts.Add(next);
                    prev = next;
                }
            }
            if (verts.Count > 0)
            {
                var arrays = new global::Godot.Collections.Array();
                arrays.Resize((int)Mesh.ArrayType.Max);
                arrays[(int)Mesh.ArrayType.Vertex] = verts.ToArray();
                mesh.AddSurfaceFromArrays(Mesh.PrimitiveType.Lines, arrays);
                _hoverPathNode.Mesh = mesh;
            }
        }

        Unit? hoveredEnemy = state.GetAliveUnitAt(cell);
        if (hoveredEnemy != null && hoveredEnemy.Team == Team.Enemy && activeMode is VerbMode.Move or VerbMode.Attack)
        {
            double maxRange = state.GetEffectiveAttackRange(selected, hoveredEnemy);
            double dist = selected.Position.EuclideanDistance(hoveredEnemy.Position);
            int dmg = state.ComputeExpectedAttackDamage(selected, hoveredEnemy, out var los);
            string shieldNote = hoveredEnemy.Archetype == UnitArchetype.Colossus && !hoveredEnemy.IsStaggered
                ? " (ARMORED: Stagger w/ Blast/Collapse/Shock)"
                : (hoveredEnemy.RangedArmor > 0 ? " (Armor -1)" : "");
            string elevNote = los.HasHighGround ? " [+HG]" : (los.HasLowGround ? " [-LG]" : "");
            string text = dist > maxRange
                ? $"OUT OF RANGE ({dist:F1}m > {maxRange:F1}m)"
                : (los.HasLineOfSight
                    ? $"{dmg} DMG [{los.Cover}]{elevNote}{shieldNote}"
                    : "BLOCKED (No LOS)");

            _hoverTipLabel.Text = text;
            _hoverTipLabel.Position = new Vector3(hoveredEnemy.Position.X + 0.5f, (float)hoveredEnemy.WorldY + 2.65f, hoveredEnemy.Position.Z + 0.5f);
            _hoverTipLabel.Modulate = los.HasLineOfSight && dist <= maxRange
                ? new Color(1.0f, 0.92f, 0.35f)
                : new Color(1.0f, 0.35f, 0.35f);
            _hoverTipLabel.Visible = true;
        }
    }

    private static string ShortArch(UnitArchetype a) => a switch
    {
        UnitArchetype.Shieldbearer => "SHIELD",
        UnitArchetype.Pyromancer => "PYRO",
        UnitArchetype.EnemySapper => "SAPPER",
        UnitArchetype.Colossus => "COLOSSUS",
        _ => "SENTINEL"
    };

    private static Node3D CreateUnitNode(Unit unit)
    {
        var root = new Node3D { Name = $"Unit_{unit.Id}" };
        bool isColossus = unit.Archetype == UnitArchetype.Colossus;

        if (isColossus)
        {
            EnsureColossusAssets();
            var basaltMat = new StandardMaterial3D { AlbedoColor = new Color(0.28f, 0.29f, 0.33f), Metallic = 0.25f, Roughness = 0.65f };
            var trimMat = new StandardMaterial3D { AlbedoColor = new Color(0.56f, 0.44f, 0.22f), Metallic = 0.72f, Roughness = 0.34f };
            var coreMat = new StandardMaterial3D
            {
                AlbedoColor = new Color(1.0f, 0.65f, 0.15f),
                EmissionEnabled = true,
                Emission = new Color(1.0f, 0.62f, 0.12f),
                EmissionEnergyMultiplier = 2.0f
            };
            // Pedestal plinth + heavy stone legs
            root.AddChild(new MeshInstance3D { Mesh = new CylinderMesh { TopRadius = 0.56f, BottomRadius = 0.66f, Height = 0.22f, RadialSegments = 12 }, Position = new Vector3(0, 0.11f, 0), MaterialOverride = basaltMat });
            root.AddChild(new MeshInstance3D { Mesh = new BoxMesh { Size = new Vector3(0.32f, 0.65f, 0.36f) }, Position = new Vector3(-0.26f, 0.52f, 0), MaterialOverride = basaltMat });
            root.AddChild(new MeshInstance3D { Mesh = new BoxMesh { Size = new Vector3(0.32f, 0.65f, 0.36f) }, Position = new Vector3(0.26f, 0.52f, 0), MaterialOverride = basaltMat });
            // ARAP-deformed + UV-Atlas-baked Stone Colossus torso with glowing carved rune sigils
            root.AddChild(new MeshInstance3D
            {
                Name = "ColossusTorso",
                Mesh = unit.IsStaggered ? _colossusStaggeredMesh : _colossusArmoredMesh,
                MaterialOverride = unit.IsStaggered ? _colossusStaggeredMat : _colossusArmoredMat
            });
            root.AddChild(new MeshInstance3D { Mesh = new BoxMesh { Size = new Vector3(1.52f, 0.44f, 0.68f) }, Position = new Vector3(0, 1.62f, 0), MaterialOverride = trimMat });
            root.AddChild(new MeshInstance3D { Mesh = new BoxMesh { Size = new Vector3(0.26f, 0.78f, 0.28f) }, Position = new Vector3(-0.62f, 1.02f, 0.08f), MaterialOverride = basaltMat });
            root.AddChild(new MeshInstance3D { Mesh = new BoxMesh { Size = new Vector3(0.26f, 0.78f, 0.28f) }, Position = new Vector3(0.62f, 1.02f, 0.08f), MaterialOverride = basaltMat });
            // Horned helm + pulsing rune core
            root.AddChild(new MeshInstance3D { Mesh = new BoxMesh { Size = new Vector3(0.48f, 0.46f, 0.50f) }, Position = new Vector3(0, 2.02f, 0), MaterialOverride = basaltMat });
            root.AddChild(new MeshInstance3D { Mesh = new BoxMesh { Size = new Vector3(0.12f, 0.36f, 0.14f) }, Position = new Vector3(-0.24f, 2.28f, 0), RotationDegrees = new Vector3(0, 0, 18), MaterialOverride = trimMat });
            root.AddChild(new MeshInstance3D { Mesh = new BoxMesh { Size = new Vector3(0.12f, 0.36f, 0.14f) }, Position = new Vector3(0.24f, 2.28f, 0), RotationDegrees = new Vector3(0, 0, -18), MaterialOverride = trimMat });
            root.AddChild(new MeshInstance3D { Name = "ColossusCore", Mesh = new SphereMesh { Radius = 0.15f, RadialSegments = 12, Rings = 6 }, Position = new Vector3(0, 1.26f, 0.35f), MaterialOverride = coreMat });

            var orbit = new Node3D { Name = "OrbitGroup", Position = new Vector3(0, 1.75f, 0) };
            for (int r = 0; r < 2; r++)
            {
                float sx = r == 0 ? 0.92f : -0.92f;
                orbit.AddChild(new MeshInstance3D { Mesh = new BoxMesh { Size = new Vector3(0.16f, 0.30f, 0.16f) }, Position = new Vector3(sx, 0, 0), RotationDegrees = new Vector3(20, 45, 0), MaterialOverride = coreMat });
            }
            root.AddChild(orbit);
        }
        else
        {
            (Color primary, Color armor, Color visorCol) = unit.Team == Team.Player
                ? unit.Archetype switch
                {
                    UnitArchetype.Ranger => (new Color(0.11f, 0.56f, 0.46f), new Color(0.76f, 0.86f, 0.84f), new Color(0.25f, 1.0f, 0.72f)),
                    UnitArchetype.Geomancer => (new Color(0.72f, 0.52f, 0.14f), new Color(0.95f, 0.88f, 0.66f), new Color(1.0f, 0.86f, 0.24f)),
                    UnitArchetype.Sapper => (new Color(0.18f, 0.46f, 0.72f), new Color(0.84f, 0.92f, 0.98f), new Color(0.32f, 0.96f, 1.0f)),
                    _ => (new Color(0.15f, 0.52f, 0.82f), new Color(0.82f, 0.89f, 0.96f), new Color(0.30f, 0.92f, 1.0f))
                }
                : unit.Archetype switch
                {
                    UnitArchetype.Shieldbearer => (new Color(0.36f, 0.22f, 0.52f), new Color(0.24f, 0.24f, 0.28f), new Color(0.95f, 0.25f, 0.32f)),
                    UnitArchetype.Pyromancer => (new Color(0.74f, 0.26f, 0.10f), new Color(0.20f, 0.16f, 0.16f), new Color(1.0f, 0.58f, 0.12f)),
                    UnitArchetype.EnemySapper => (new Color(0.68f, 0.48f, 0.12f), new Color(0.24f, 0.22f, 0.20f), new Color(1.0f, 0.42f, 0.15f)),
                    _ => (new Color(0.66f, 0.18f, 0.18f), new Color(0.22f, 0.21f, 0.24f), new Color(1.0f, 0.25f, 0.22f))
                };

            var clothMat = new StandardMaterial3D { AlbedoColor = primary, Roughness = 0.58f };
            var metalMat = new StandardMaterial3D { AlbedoColor = armor, Metallic = 0.58f, Roughness = 0.32f };
            var darkMat = new StandardMaterial3D { AlbedoColor = new Color(0.15f, 0.17f, 0.20f), Metallic = 0.45f, Roughness = 0.48f };
            var visorMat = new StandardMaterial3D
            {
                AlbedoColor = visorCol,
                EmissionEnabled = true,
                Emission = visorCol,
                EmissionEnergyMultiplier = 2.4f
            };

            // Grounded metallic plinth
            root.AddChild(new MeshInstance3D
            {
                Mesh = new CylinderMesh { TopRadius = 0.36f, BottomRadius = 0.41f, Height = 0.12f, RadialSegments = 16 },
                Position = new Vector3(0, 0.06f, 0),
                MaterialOverride = darkMat
            });

            // Boots / greaves + armored torso + waist sash
            root.AddChild(new MeshInstance3D { Mesh = new BoxMesh { Size = new Vector3(0.14f, 0.40f, 0.16f) }, Position = new Vector3(-0.11f, 0.30f, 0), MaterialOverride = darkMat });
            root.AddChild(new MeshInstance3D { Mesh = new BoxMesh { Size = new Vector3(0.14f, 0.40f, 0.16f) }, Position = new Vector3(0.11f, 0.30f, 0), MaterialOverride = darkMat });
            root.AddChild(new MeshInstance3D { Mesh = new CylinderMesh { TopRadius = 0.22f, BottomRadius = 0.18f, Height = 0.54f, RadialSegments = 12 }, Position = new Vector3(0, 0.74f, 0), MaterialOverride = clothMat });
            var (cuirassMesh, cuirassMat) = EnsureHeroCuirassAsset(unit.Archetype, primary, armor, visorCol);
            root.AddChild(new MeshInstance3D { Name = "CuirassAtlas", Mesh = cuirassMesh, MaterialOverride = cuirassMat });

            // Twin shoulder pauldrons
            root.AddChild(new MeshInstance3D { Mesh = new BoxMesh { Size = new Vector3(0.16f, 0.18f, 0.24f) }, Position = new Vector3(-0.26f, 0.96f, 0), RotationDegrees = new Vector3(0, 0, 12), MaterialOverride = metalMat });
            root.AddChild(new MeshInstance3D { Mesh = new BoxMesh { Size = new Vector3(0.16f, 0.18f, 0.24f) }, Position = new Vector3(0.26f, 0.96f, 0), RotationDegrees = new Vector3(0, 0, -12), MaterialOverride = metalMat });

            // Sculpted helm + emissive visor slit
            root.AddChild(new MeshInstance3D { Mesh = new SphereMesh { Radius = 0.19f, RadialSegments = 14, Rings = 8 }, Position = new Vector3(0, 1.24f, 0), MaterialOverride = metalMat });
            root.AddChild(new MeshInstance3D { Mesh = new BoxMesh { Size = new Vector3(0.24f, 0.06f, 0.08f) }, Position = new Vector3(0, 1.25f, 0.16f), MaterialOverride = visorMat });

            // Archetype silhouette equipment
            if (unit.Archetype == UnitArchetype.Vanguard)
            {
                // Tactical cloak + Seismic Maul
                root.AddChild(new MeshInstance3D { Mesh = new BoxMesh { Size = new Vector3(0.38f, 0.62f, 0.06f) }, Position = new Vector3(0, 0.72f, -0.17f), RotationDegrees = new Vector3(8, 0, 0), MaterialOverride = clothMat });
                root.AddChild(new MeshInstance3D { Mesh = new CylinderMesh { TopRadius = 0.03f, BottomRadius = 0.03f, Height = 1.05f }, Position = new Vector3(0.34f, 0.72f, 0.16f), RotationDegrees = new Vector3(-22, 0, 0), MaterialOverride = darkMat });
                root.AddChild(new MeshInstance3D { Mesh = new BoxMesh { Size = new Vector3(0.24f, 0.30f, 0.24f) }, Position = new Vector3(0.34f, 1.18f, 0.34f), MaterialOverride = visorMat });
            }
            else if (unit.Archetype == UnitArchetype.Sapper)
            {
                // Demolition pack + glowing Phase Core + Carbine
                root.AddChild(new MeshInstance3D { Mesh = new BoxMesh { Size = new Vector3(0.28f, 0.34f, 0.18f) }, Position = new Vector3(0, 0.84f, -0.22f), MaterialOverride = darkMat });
                root.AddChild(new MeshInstance3D { Mesh = new SphereMesh { Radius = 0.09f }, Position = new Vector3(0, 0.86f, -0.31f), MaterialOverride = visorMat });
                root.AddChild(new MeshInstance3D { Mesh = new BoxMesh { Size = new Vector3(0.08f, 0.08f, 0.56f) }, Position = new Vector3(0.22f, 0.82f, 0.26f), MaterialOverride = darkMat });
            }
            else if (unit.Archetype == UnitArchetype.Ranger)
            {
                // Ranger hooded mantle + Long Rail-Sniper Rifle
                root.AddChild(new MeshInstance3D { Mesh = new BoxMesh { Size = new Vector3(0.36f, 0.58f, 0.06f) }, Position = new Vector3(0, 0.76f, -0.18f), RotationDegrees = new Vector3(10, 0, 0), MaterialOverride = clothMat });
                root.AddChild(new MeshInstance3D { Mesh = new BoxMesh { Size = new Vector3(0.07f, 0.09f, 1.02f) }, Position = new Vector3(0.22f, 0.86f, 0.36f), MaterialOverride = darkMat });
                root.AddChild(new MeshInstance3D { Mesh = new BoxMesh { Size = new Vector3(0.04f, 0.04f, 0.72f) }, Position = new Vector3(0.22f, 0.91f, 0.44f), MaterialOverride = visorMat });
            }
            else if (unit.Archetype == UnitArchetype.Geomancer)
            {
                // Golden mantle + Arcane Spire Staff + Orbiting Stone Shards
                root.AddChild(new MeshInstance3D { Mesh = new CylinderMesh { TopRadius = 0.03f, BottomRadius = 0.03f, Height = 1.28f }, Position = new Vector3(0.32f, 0.78f, 0.10f), MaterialOverride = darkMat });
                root.AddChild(new MeshInstance3D { Mesh = new SphereMesh { Radius = 0.13f, RadialSegments = 4, Rings = 2 }, Scale = new Vector3(0.8f, 1.4f, 0.8f), Position = new Vector3(0.32f, 1.48f, 0.10f), MaterialOverride = visorMat });
                var orbit = new Node3D { Name = "OrbitGroup", Position = new Vector3(0, 0.96f, 0) };
                orbit.AddChild(new MeshInstance3D { Mesh = new BoxMesh { Size = new Vector3(0.11f, 0.18f, 0.11f) }, Position = new Vector3(-0.42f, 0.12f, 0), MaterialOverride = metalMat });
                orbit.AddChild(new MeshInstance3D { Mesh = new BoxMesh { Size = new Vector3(0.11f, 0.18f, 0.11f) }, Position = new Vector3(0.42f, -0.05f, 0), MaterialOverride = metalMat });
                root.AddChild(orbit);
            }
            else if (unit.Archetype == UnitArchetype.Shieldbearer)
            {
                root.AddChild(new MeshInstance3D { Mesh = new BoxMesh { Size = new Vector3(0.60f, 0.86f, 0.11f) }, Position = new Vector3(-0.08f, 0.68f, 0.30f), MaterialOverride = metalMat });
                root.AddChild(new MeshInstance3D { Mesh = new BoxMesh { Size = new Vector3(0.08f, 0.72f, 0.05f) }, Position = new Vector3(-0.08f, 0.70f, 0.35f), MaterialOverride = clothMat });
            }
            else if (unit.Archetype == UnitArchetype.Pyromancer)
            {
                root.AddChild(new MeshInstance3D { Mesh = new BoxMesh { Size = new Vector3(0.08f, 0.24f, 0.08f) }, Position = new Vector3(-0.14f, 1.42f, 0), RotationDegrees = new Vector3(0, 0, 18), MaterialOverride = metalMat });
                root.AddChild(new MeshInstance3D { Mesh = new BoxMesh { Size = new Vector3(0.08f, 0.24f, 0.08f) }, Position = new Vector3(0.14f, 1.42f, 0), RotationDegrees = new Vector3(0, 0, -18), MaterialOverride = metalMat });
                root.AddChild(new MeshInstance3D { Mesh = new SphereMesh { Radius = 0.13f }, Position = new Vector3(0.32f, 1.18f, 0.12f), MaterialOverride = visorMat });
            }
            else if (unit.Archetype == UnitArchetype.EnemySapper)
            {
                root.AddChild(new MeshInstance3D { Mesh = new BoxMesh { Size = new Vector3(0.28f, 0.30f, 0.18f) }, Position = new Vector3(0, 0.82f, -0.22f), MaterialOverride = clothMat });
                root.AddChild(new MeshInstance3D { Mesh = new BoxMesh { Size = new Vector3(0.06f, 0.64f, 0.06f) }, Position = new Vector3(0.30f, 0.78f, 0.18f), RotationDegrees = new Vector3(-30, 0, 0), MaterialOverride = darkMat });
            }
            else
            {
                root.AddChild(new MeshInstance3D { Mesh = new BoxMesh { Size = new Vector3(0.08f, 0.08f, 0.65f) }, Position = new Vector3(0.24f, 0.82f, 0.24f), MaterialOverride = darkMat });
            }
        }

        // 3D Diegetic Health Bar above figurine
        float hpBarY = isColossus ? 2.66f : 1.78f;
        float hpBarW = isColossus ? 1.16f : 0.72f;
        Color barCol = unit.Team == Team.Player
            ? new Color(0.22f, 0.92f, 0.65f)
            : (isColossus ? new Color(1.0f, 0.65f, 0.14f) : new Color(0.95f, 0.24f, 0.24f));
        root.AddChild(new MeshInstance3D
        {
            Mesh = new BoxMesh { Size = new Vector3(hpBarW + 0.06f, 0.10f, 0.05f) },
            Position = new Vector3(0, hpBarY, 0),
            MaterialOverride = new StandardMaterial3D { ShadingMode = BaseMaterial3D.ShadingModeEnum.Unshaded, AlbedoColor = new Color(0.05f, 0.06f, 0.09f, 0.90f) },
            CastShadow = GeometryInstance3D.ShadowCastingSetting.Off
        });
        root.AddChild(new MeshInstance3D
        {
            Name = "HpBarFill",
            Mesh = new BoxMesh { Size = new Vector3(hpBarW, 0.06f, 0.06f) },
            Position = new Vector3(0, hpBarY, 0),
            MaterialOverride = new StandardMaterial3D
            {
                ShadingMode = BaseMaterial3D.ShadingModeEnum.Unshaded,
                AlbedoColor = barCol,
                EmissionEnabled = true,
                Emission = barCol,
                EmissionEnergyMultiplier = 1.4f
            },
            CastShadow = GeometryInstance3D.ShadowCastingSetting.Off
        });

        var owMat = new StandardMaterial3D
        {
            ShadingMode = BaseMaterial3D.ShadingModeEnum.Unshaded,
            AlbedoColor = new Color(1.0f, 0.95f, 0.25f, 0.95f),
            EmissionEnabled = true,
            Emission = new Color(1.0f, 0.85f, 0.15f),
            EmissionEnergyMultiplier = 1.8f
        };
        root.AddChild(new MeshInstance3D
        {
            Name = "OverwatchRing",
            Mesh = new TorusMesh { InnerRadius = isColossus ? 0.70f : 0.46f, OuterRadius = isColossus ? 0.82f : 0.52f, Rings = 20, RingSegments = 8 },
            Position = new Vector3(0, isColossus ? 2.48f : 1.56f, 0),
            MaterialOverride = owMat,
            Visible = unit.IsOverwatch,
            CastShadow = GeometryInstance3D.ShadowCastingSetting.Off
        });

        var ringMat = new StandardMaterial3D
        {
            ShadingMode = BaseMaterial3D.ShadingModeEnum.Unshaded,
            AlbedoColor = new Color(1.0f, 0.88f, 0.20f),
            EmissionEnabled = true,
            Emission = new Color(1.0f, 0.82f, 0.12f),
            EmissionEnergyMultiplier = 2.0f
        };
        root.AddChild(new MeshInstance3D
        {
            Name = "SelectionRing",
            Mesh = new TorusMesh { InnerRadius = isColossus ? 0.72f : 0.42f, OuterRadius = isColossus ? 0.84f : 0.49f, Rings = 24, RingSegments = 10 },
            Position = new Vector3(0, 0.04f, 0),
            MaterialOverride = ringMat,
            Visible = false,
            CastShadow = GeometryInstance3D.ShadowCastingSetting.Off
        });

        root.AddChild(new Label3D
        {
            Name = "StatusLabel",
            Position = new Vector3(0, isColossus ? 2.92f : 2.02f, 0),
            Billboard = BaseMaterial3D.BillboardModeEnum.Enabled,
            FontSize = 22,
            PixelSize = 0.0082f,
            OutlineSize = 8,
            Modulate = Colors.White,
            OutlineModulate = new Color(0.04f, 0.05f, 0.08f)
        });

        return root;
    }

    private static ArrayMesh BuildReachableNodesMesh(TerrainWorld world, IEnumerable<GridNode> nodes)
    {
        var mesh = new ArrayMesh();
        var verts = new List<Vector3>();
        var indices = new List<int>();
        int idx = 0;

        foreach (var n in nodes)
        {
            if (!world.TryGetSurfaceForLayer(n.X + 0.5, n.Z + 0.5, n.Layer, out var hit))
                continue;

            float y = (float)hit.Y + 0.04f;
            float x0 = n.X + 0.08f;
            float x1 = n.X + 0.92f;
            float z0 = n.Z + 0.08f;
            float z1 = n.Z + 0.92f;

            verts.Add(new Vector3(x0, y, z0));
            verts.Add(new Vector3(x1, y, z0));
            verts.Add(new Vector3(x1, y, z1));
            verts.Add(new Vector3(x0, y, z1));

            indices.Add(idx); indices.Add(idx + 1); indices.Add(idx + 2);
            indices.Add(idx); indices.Add(idx + 2); indices.Add(idx + 3);
            idx += 4;
        }

        if (verts.Count == 0)
            return mesh;

        var arrays = new global::Godot.Collections.Array();
        arrays.Resize((int)Mesh.ArrayType.Max);
        arrays[(int)Mesh.ArrayType.Vertex] = verts.ToArray();
        arrays[(int)Mesh.ArrayType.Index] = indices.ToArray();
        mesh.AddSurfaceFromArrays(Mesh.PrimitiveType.Triangles, arrays);
        return mesh;
    }

    private static ArrayMesh BuildReachableMesh(TerrainWorld world, IEnumerable<GridCoord> cells)
    {
        var mesh = new ArrayMesh();
        var verts = new List<Vector3>();
        var indices = new List<int>();
        int idx = 0;

        foreach (var c in cells)
        {
            if (!world.TryGetTopSolidSurface(c.X + 0.5, c.Z + 0.5, out var hit))
                continue;

            float y = (float)hit.Y + 0.04f;
            float x0 = c.X + 0.08f;
            float x1 = c.X + 0.92f;
            float z0 = c.Z + 0.08f;
            float z1 = c.Z + 0.92f;

            verts.Add(new Vector3(x0, y, z0));
            verts.Add(new Vector3(x1, y, z0));
            verts.Add(new Vector3(x1, y, z1));
            verts.Add(new Vector3(x0, y, z1));

            indices.Add(idx); indices.Add(idx + 1); indices.Add(idx + 2);
            indices.Add(idx); indices.Add(idx + 2); indices.Add(idx + 3);
            idx += 4;
        }

        if (verts.Count == 0)
            return mesh;

        var arrays = new global::Godot.Collections.Array();
        arrays.Resize((int)Mesh.ArrayType.Max);
        arrays[(int)Mesh.ArrayType.Vertex] = verts.ToArray();
        arrays[(int)Mesh.ArrayType.Index] = indices.ToArray();
        mesh.AddSurfaceFromArrays(Mesh.PrimitiveType.Triangles, arrays);
        return mesh;
    }

    private static ArrayMesh BuildLosMesh(GameState state, Unit attacker)
    {
        var mesh = new ArrayMesh();
        var verts = new List<Vector3>();
        var colors = new List<Color>();

        var p0 = new Vector3(attacker.Position.X + 0.5f, (float)attacker.WorldY + 1.35f, attacker.Position.Z + 0.5f);

        foreach (var enemy in state.AliveEnemies)
        {
            double dist = attacker.Position.EuclideanDistance(enemy.Position);
            if (dist > GameState.AttackRange + 4.0)
                continue;

            var los = LineOfSight.Evaluate(state.World, attacker, enemy);
            Color col = los.Cover switch
            {
                CoverLevel.None => new Color(0.25f, 0.95f, 0.45f, 0.70f),
                CoverLevel.Half => new Color(0.95f, 0.85f, 0.20f, 0.70f),
                CoverLevel.Full => new Color(0.95f, 0.55f, 0.15f, 0.70f),
                _ => new Color(0.90f, 0.22f, 0.22f, 0.35f)
            };

            var p1 = new Vector3(enemy.Position.X + 0.5f, (float)enemy.WorldY + 1.15f, enemy.Position.Z + 0.5f);
            verts.Add(p0); verts.Add(p1);
            colors.Add(col); colors.Add(col);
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

    private static ArrayMesh? BuildIntentTelegraphMesh(GameState state)
    {
        if (state.PendingEnemyIntents.Count == 0)
            return null;

        var verts = new List<Vector3>();
        var colors = new List<Color>();

        foreach (var intent in state.PendingEnemyIntents)
        {
            if (intent.Kind == IntentKind.Advance)
                continue;

            Unit? enemy = state.GetUnit(intent.EnemyId);
            if (enemy == null || !enemy.IsAlive)
                continue;

            double ty = state.World.TryGetTopSolidSurface(intent.TargetCell.X + 0.5, intent.TargetCell.Z + 0.5, out var h)
                ? h.Y
                : 0.0;

            Vector3 start = new(enemy.Position.X + 0.5f, (float)enemy.WorldY + 1.45f, enemy.Position.Z + 0.5f);
            Vector3 end = new(intent.TargetCell.X + 0.5f, (float)ty + 0.45f, intent.TargetCell.Z + 0.5f);
            Vector3 mid = (start + end) * 0.5f + new Vector3(0, 1.35f, 0);

            Color col = intent.Kind switch
            {
                IntentKind.Ignite => new Color(1.0f, 0.45f, 0.08f, 0.95f),
                IntentKind.DigDike => new Color(0.25f, 0.85f, 1.0f, 0.95f),
                _ => new Color(1.0f, 0.20f, 0.22f, 0.95f)
            };

            // Curved warning arc + target diamond
            verts.Add(start); verts.Add(mid);
            colors.Add(col); colors.Add(col);
            verts.Add(mid); verts.Add(end);
            colors.Add(col); colors.Add(col);

            float r = 0.42f;
            float yRing = (float)ty + 0.08f;
            Vector3 c = new(intent.TargetCell.X + 0.5f, yRing, intent.TargetCell.Z + 0.5f);
            Vector3 a = c + new Vector3(-r, 0, 0);
            Vector3 b = c + new Vector3(0, 0, -r);
            Vector3 d = c + new Vector3(r, 0, 0);
            Vector3 e = c + new Vector3(0, 0, r);
            verts.Add(a); verts.Add(b); colors.Add(col); colors.Add(col);
            verts.Add(b); verts.Add(d); colors.Add(col); colors.Add(col);
            verts.Add(d); verts.Add(e); colors.Add(col); colors.Add(col);
            verts.Add(e); verts.Add(a); colors.Add(col); colors.Add(col);
        }

        if (verts.Count == 0)
            return null;

        var mesh = new ArrayMesh();
        var arrays = new global::Godot.Collections.Array();
        arrays.Resize((int)Mesh.ArrayType.Max);
        arrays[(int)Mesh.ArrayType.Vertex] = verts.ToArray();
        arrays[(int)Mesh.ArrayType.Color] = colors.ToArray();
        mesh.AddSurfaceFromArrays(Mesh.PrimitiveType.Lines, arrays);
        return mesh;
    }
}
