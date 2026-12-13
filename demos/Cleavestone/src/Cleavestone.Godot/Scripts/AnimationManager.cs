using System;
using System.Collections.Generic;
using Cleavestone.Core.Geometry;
using g3;
using Godot;

namespace Cleavestone.Godot.Scripts;

public sealed class AnimationManager
{
    private sealed class ActiveFx
    {
        public required Node3D Node { get; init; }
        public float Elapsed { get; set; }
        public required float Duration { get; init; }
        public required Action<float> Update { get; init; }
        public Action? OnComplete { get; init; }
    }

    private readonly Node3D _root;
    private readonly List<ActiveFx> _active = new();
    private float _shakeRemaining;
    private float _shakeIntensity;

    public AnimationManager(Node3D parent)
    {
        _root = new Node3D { Name = "AnimationsAndFx" };
        parent.AddChild(_root);
    }

    public Vector3 CurrentCameraShakeOffset { get; private set; } = Vector3.Zero;

    public static Color ColorFromTag(string tag) => tag switch
    {
        "red" => new Color(1.0f, 0.28f, 0.25f),
        "orange" => new Color(1.0f, 0.60f, 0.16f),
        "cyan" => new Color(0.35f, 0.92f, 1.0f),
        "gold" => new Color(1.0f, 0.88f, 0.22f),
        _ => Colors.White
    };

    public void TriggerShake(float intensity = 0.22f, float duration = 0.25f)
    {
        _shakeIntensity = Math.Max(_shakeIntensity, intensity);
        _shakeRemaining = Math.Max(_shakeRemaining, duration);
    }

    private static Basis BasisFromY(Vector3 yAxis)
    {
        Vector3 y = yAxis.LengthSquared() > 1e-6f ? yAxis.Normalized() : Vector3.Up;
        Vector3 refVec = MathF.Abs(y.Dot(Vector3.Forward)) < 0.92f ? Vector3.Forward : Vector3.Right;
        Vector3 x = y.Cross(refVec).Normalized();
        Vector3 z = x.Cross(y).Normalized();
        return new Basis(x, y, z);
    }

    public void SpawnShotTracer(Vector3 from, Vector3 to, Color color)
    {
        Vector3 delta = to - from;
        float len = delta.Length();
        if (len < 0.05f) return;

        var mat = new StandardMaterial3D
        {
            ShadingMode = BaseMaterial3D.ShadingModeEnum.Unshaded,
            AlbedoColor = color,
            EmissionEnabled = true,
            Emission = color,
            EmissionEnergyMultiplier = 3.2f,
            Transparency = BaseMaterial3D.TransparencyEnum.Alpha
        };
        var beam = new MeshInstance3D
        {
            Mesh = new CylinderMesh { TopRadius = 0.042f, BottomRadius = 0.042f, Height = len, RadialSegments = 8 },
            Transform = new Transform3D(BasisFromY(delta), (from + to) * 0.5f),
            MaterialOverride = mat,
            CastShadow = GeometryInstance3D.ShadowCastingSetting.Off
        };
        _root.AddChild(beam);
        _active.Add(new ActiveFx
        {
            Node = beam,
            Duration = 0.28f,
            Update = t =>
            {
                float a = 1.0f - t;
                mat.AlbedoColor = new Color(color.R, color.G, color.B, a);
                mat.EmissionEnergyMultiplier = 3.2f * a;
            }
        });
    }

    public void SpawnBlastRing(Vector3 center, float maxRadius = 2.2f)
    {
        var mat = new StandardMaterial3D
        {
            ShadingMode = BaseMaterial3D.ShadingModeEnum.Unshaded,
            AlbedoColor = new Color(1.0f, 0.58f, 0.16f, 0.88f),
            EmissionEnabled = true,
            Emission = new Color(1.0f, 0.45f, 0.08f),
            EmissionEnergyMultiplier = 2.8f,
            Transparency = BaseMaterial3D.TransparencyEnum.Alpha
        };
        var sphere = new MeshInstance3D
        {
            Mesh = new SphereMesh { Radius = 0.5f, Height = 1.0f, RadialSegments = 14, Rings = 8 },
            Position = center,
            MaterialOverride = mat,
            CastShadow = GeometryInstance3D.ShadowCastingSetting.Off
        };
        _root.AddChild(sphere);

        var ringMat = new StandardMaterial3D
        {
            ShadingMode = BaseMaterial3D.ShadingModeEnum.Unshaded,
            AlbedoColor = new Color(1.0f, 0.80f, 0.28f, 0.90f),
            EmissionEnabled = true,
            Emission = new Color(1.0f, 0.72f, 0.18f),
            EmissionEnergyMultiplier = 2.4f,
            Transparency = BaseMaterial3D.TransparencyEnum.Alpha
        };
        var torus = new MeshInstance3D
        {
            Mesh = new TorusMesh { InnerRadius = 0.65f, OuterRadius = 0.88f, Rings = 24, RingSegments = 8 },
            Position = center + new Vector3(0, 0.12f, 0),
            MaterialOverride = ringMat,
            CastShadow = GeometryInstance3D.ShadowCastingSetting.Off
        };
        _root.AddChild(torus);

        TriggerShake(0.28f, 0.30f);
        SpawnFlashLight(center + new Vector3(0, 0.6f, 0), new Color(1.0f, 0.58f, 0.18f), 5.0f, 9.0f, 0.35f);

        _active.Add(new ActiveFx
        {
            Node = sphere,
            Duration = 0.34f,
            Update = t =>
            {
                float s = Mathf.Lerp(0.4f, maxRadius * 2.0f, t);
                sphere.Scale = new Vector3(s, s, s);
                mat.AlbedoColor = new Color(1.0f, 0.55f, 0.15f, (1.0f - t) * 0.70f);
                float ts = Mathf.Lerp(0.5f, maxRadius * 1.45f, t);
                torus.Scale = new Vector3(ts, 1f, ts);
                ringMat.AlbedoColor = new Color(1.0f, 0.80f, 0.28f, (1.0f - t) * 0.85f);
            },
            OnComplete = () => torus.QueueFree()
        });
    }

    public void SpawnFlashLight(Vector3 pos, Color color, float energy = 4.0f, float range = 7.0f, float duration = 0.28f)
    {
        var light = new OmniLight3D
        {
            Position = pos,
            LightColor = color,
            LightEnergy = energy,
            OmniRange = range,
            ShadowEnabled = false
        };
        _root.AddChild(light);
        _active.Add(new ActiveFx
        {
            Node = light,
            Duration = duration,
            Update = t => { light.LightEnergy = Mathf.Lerp(energy, 0f, t); }
        });
    }

    public void SpawnGrappleLine(Vector3 from, Vector3 to) =>
        SpawnShotTracer(from, to, new Color(0.32f, 1.0f, 0.78f));

    public void SpawnAqueductCascade(Vector3 origin)
    {
        TriggerShake(0.45f, 0.55f);
        SpawnFlashLight(origin, new Color(0.25f, 0.92f, 1.0f), 6.0f, 14.0f, 0.55f);

        var colMat = ProceduralMaterials.CreateWaterfallMaterial();
        var column = new MeshInstance3D
        {
            Mesh = new CylinderMesh { TopRadius = 0.68f, BottomRadius = 1.45f, Height = 5.4f, RadialSegments = 16 },
            Position = origin - new Vector3(0, 2.5f, 0),
            MaterialOverride = colMat,
            CastShadow = GeometryInstance3D.ShadowCastingSetting.Off
        };
        _root.AddChild(column);

        var splashMat = new StandardMaterial3D
        {
            ShadingMode = BaseMaterial3D.ShadingModeEnum.Unshaded,
            AlbedoColor = new Color(0.75f, 0.96f, 1.0f, 0.85f),
            EmissionEnabled = true,
            Emission = new Color(0.45f, 0.90f, 1.0f),
            EmissionEnergyMultiplier = 1.6f,
            Transparency = BaseMaterial3D.TransparencyEnum.Alpha
        };
        var splashRing = new MeshInstance3D
        {
            Mesh = new TorusMesh { InnerRadius = 0.9f, OuterRadius = 1.55f, Rings = 24, RingSegments = 8 },
            Position = origin - new Vector3(0, 5.15f, 0),
            MaterialOverride = splashMat,
            CastShadow = GeometryInstance3D.ShadowCastingSetting.Off
        };
        _root.AddChild(splashRing);

        _active.Add(new ActiveFx
        {
            Node = column,
            Duration = 0.80f,
            Update = t =>
            {
                column.Scale = new Vector3(Mathf.Lerp(0.85f, 1.45f, t), 1f, Mathf.Lerp(0.85f, 1.45f, t));
                float rs = Mathf.Lerp(0.75f, 2.65f, t);
                splashRing.Scale = new Vector3(rs, 1f, rs);
                splashMat.AlbedoColor = new Color(0.75f, 0.96f, 1.0f, (1f - t) * 0.82f);
            },
            OnComplete = () => splashRing.QueueFree()
        });
    }

    public void SpawnFallingChunk(DMesh3 meshBeforeDrop, MaterialKind mat, double dropDistance, Vector3 landingCenter)
    {
        if (meshBeforeDrop.TriangleCount == 0 || dropDistance <= 0.05)
            return;

        var mi = new MeshInstance3D
        {
            Mesh = MeshConverter.ToGodotArrayMesh(meshBeforeDrop),
            MaterialOverride = ProceduralMaterials.CreateTerrainMaterial(mat),
            Position = Vector3.Zero
        };
        _root.AddChild(mi);

        _active.Add(new ActiveFx
        {
            Node = mi,
            Duration = 0.36f,
            Update = t =>
            {
                float ease = t * t;
                mi.Position = new Vector3(0, (float)(-dropDistance * ease), 0);
            },
            OnComplete = () => SpawnFallDust(landingCenter)
        });
    }

    public void SpawnFallDust(Vector3 landingCenter)
    {
        var mat = new StandardMaterial3D
        {
            ShadingMode = BaseMaterial3D.ShadingModeEnum.Unshaded,
            AlbedoColor = new Color(0.85f, 0.78f, 0.65f, 0.70f),
            Transparency = BaseMaterial3D.TransparencyEnum.Alpha
        };
        var torus = new MeshInstance3D
        {
            Mesh = new TorusMesh { InnerRadius = 0.4f, OuterRadius = 0.9f },
            Position = landingCenter,
            MaterialOverride = mat,
            CastShadow = GeometryInstance3D.ShadowCastingSetting.Off
        };
        _root.AddChild(torus);
        TriggerShake(0.20f, 0.25f);

        _active.Add(new ActiveFx
        {
            Node = torus,
            Duration = 0.38f,
            Update = t =>
            {
                float s = Mathf.Lerp(0.6f, 2.5f, t);
                torus.Scale = new Vector3(s, 1.0f, s);
                mat.AlbedoColor = new Color(0.85f, 0.78f, 0.65f, (1.0f - t) * 0.65f);
            }
        });
    }

    public void SpawnFloatingText(Vector3 worldPos, string text, Color color, bool persistForCapture = false)
    {
        var label = new Label3D
        {
            Text = text,
            Position = worldPos,
            Billboard = BaseMaterial3D.BillboardModeEnum.Enabled,
            FontSize = 36,
            PixelSize = 0.0095f,
            OutlineSize = 10,
            Modulate = color,
            OutlineModulate = new Color(0.05f, 0.06f, 0.08f)
        };
        _root.AddChild(label);

        float dur = persistForCapture ? 3.0f : 1.05f;
        _active.Add(new ActiveFx
        {
            Node = label,
            Duration = dur,
            Update = t =>
            {
                float rise = persistForCapture ? 0.35f * t : 1.15f * t;
                label.Position = worldPos + new Vector3(0, rise, 0);
                float alpha = persistForCapture ? 1.0f : (t < 0.65f ? 1.0f : 1.0f - (t - 0.65f) / 0.35f);
                label.Modulate = new Color(color.R, color.G, color.B, alpha);
            }
        });
    }

    public void SpawnDebrisBurst(Vector3 center, MaterialKind matKind, int count = 6)
    {
        var col = matKind switch
        {
            MaterialKind.Wood => new Color(0.54f, 0.32f, 0.14f),
            MaterialKind.Stone => new Color(0.45f, 0.48f, 0.52f),
            MaterialKind.Ice => new Color(0.62f, 0.88f, 0.98f),
            _ => new Color(0.42f, 0.30f, 0.20f)
        };
        var mat = new StandardMaterial3D { AlbedoColor = col, Roughness = matKind == MaterialKind.Ice ? 0.16f : 0.82f };
        var chipMesh = new BoxMesh { Size = new Vector3(0.22f, 0.16f, 0.20f) };
        var rng = new Random((int)(center.X * 73 + center.Z * 37) ^ System.Environment.TickCount);

        for (int i = 0; i < count; i++)
        {
            double ang = (i / (double)count) * Math.PI * 2.0 + rng.NextDouble() * 0.5;
            float spd = 2.2f + (float)rng.NextDouble() * 3.0f;
            var rb = new RigidBody3D
            {
                Position = center + new Vector3(MathF.Cos((float)ang) * 0.25f, 0.35f, MathF.Sin((float)ang) * 0.25f),
                LinearVelocity = new Vector3(MathF.Cos((float)ang) * spd, 3.2f + (float)rng.NextDouble() * 2.4f, MathF.Sin((float)ang) * spd),
                AngularVelocity = new Vector3((float)(rng.NextDouble() * 10 - 5), (float)(rng.NextDouble() * 10 - 5), (float)(rng.NextDouble() * 10 - 5)),
                GravityScale = 1.25f,
                CollisionLayer = 0,
                CollisionMask = 0
            };
            var mi = new MeshInstance3D
            {
                Mesh = chipMesh,
                MaterialOverride = mat,
                Scale = Vector3.One * (0.65f + (float)rng.NextDouble() * 0.65f)
            };
            rb.AddChild(mi);
            _root.AddChild(rb);
            _active.Add(new ActiveFx
            {
                Node = rb,
                Duration = 0.90f,
                Update = t =>
                {
                    if (t > 0.65f)
                        mi.Scale = Vector3.One * Math.Max(0.05f, 1.0f - (t - 0.65f) / 0.35f);
                }
            });
        }
    }

    public void ClearAll()
    {
        foreach (var fx in _active)
            fx.Node.QueueFree();
        _active.Clear();
    }

    public void Update(float dt)
    {
        for (int i = _active.Count - 1; i >= 0; i--)
        {
            var fx = _active[i];
            fx.Elapsed += dt;
            float t = Math.Clamp(fx.Elapsed / fx.Duration, 0f, 1f);
            fx.Update(t);
            if (fx.Elapsed >= fx.Duration)
            {
                fx.OnComplete?.Invoke();
                fx.Node.QueueFree();
                _active.RemoveAt(i);
            }
        }

        if (_shakeRemaining > 0f)
        {
            _shakeRemaining = Math.Max(0f, _shakeRemaining - dt);
            float mag = _shakeIntensity * (_shakeRemaining / 0.25f);
            CurrentCameraShakeOffset = new Vector3(
                (float)Math.Sin(_shakeRemaining * 90.0) * mag,
                (float)Math.Cos(_shakeRemaining * 110.0) * mag * 0.6f,
                0f);
            if (_shakeRemaining <= 0f)
                _shakeIntensity = 0f;
        }
        else
        {
            CurrentCameraShakeOffset = Vector3.Zero;
        }
    }
}
