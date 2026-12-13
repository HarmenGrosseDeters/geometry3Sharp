using System;
using System.Collections.Generic;
using Godot;

namespace Cleavestone.Godot.Scripts;

public enum SoundCue
{
    Step,
    Shot,
    Dig,
    Raise,
    Blast,
    Cut,
    Collapse,
    WaterSplash,
    Freeze,
    Ignite,
    Shock,
    Push,
    UiClick,
    Victory,
    Defeat,
    Overwatch,
    SpringTrap,
    Reinforce,
    Tremor,
    PhaseSwap,
    BossStagger,
    RubbleShatter
}

public sealed class ProceduralAudio
{
    private const int SampleRate = 22050;
    private readonly List<AudioStreamPlayer> _players = new();
    private readonly Dictionary<SoundCue, AudioStreamWav> _bank = new();
    private readonly AudioStreamPlayer _windPlayer;
    private readonly AudioStreamPlayer _waterPlayer;
    private readonly AudioStreamPlayer _firePlayer;
    private int _nextPlayer;
    private bool _muted;

    public bool Muted
    {
        get => _muted;
        set
        {
            _muted = value;
            if (_muted)
            {
                _windPlayer?.Stop();
                _waterPlayer?.Stop();
                _firePlayer?.Stop();
            }
        }
    }

    public ProceduralAudio(Node parent, bool startMuted = false)
    {
        _muted = startMuted;
        var root = new Node { Name = "ProceduralAudio" };
        parent.AddChild(root);

        for (int i = 0; i < 6; i++)
        {
            var p = new AudioStreamPlayer { VolumeDb = -8.0f };
            root.AddChild(p);
            _players.Add(p);
        }

        BuildSoundBank();

        _windPlayer = new AudioStreamPlayer { Stream = SynthesizeAmbientWind(), VolumeDb = -24.0f };
        _waterPlayer = new AudioStreamPlayer { Stream = SynthesizeAmbientWater(), VolumeDb = -25.0f };
        _firePlayer = new AudioStreamPlayer { Stream = SynthesizeAmbientFire(), VolumeDb = -22.0f };
        root.AddChild(_windPlayer);
        root.AddChild(_waterPlayer);
        root.AddChild(_firePlayer);
    }

    public void UpdateAmbience(int fireCellCount, bool hasWater)
    {
        if (_muted)
        {
            _windPlayer.Stop();
            _waterPlayer.Stop();
            _firePlayer.Stop();
            return;
        }

        if (!_windPlayer.Playing) _windPlayer.Play();
        if (hasWater && !_waterPlayer.Playing) _waterPlayer.Play();
        else if (!hasWater && _waterPlayer.Playing) _waterPlayer.Stop();

        if (fireCellCount > 0 && !_firePlayer.Playing) _firePlayer.Play();
        else if (fireCellCount == 0 && _firePlayer.Playing) _firePlayer.Stop();
    }

    public void Play(SoundCue cue)
    {
        if (Muted || !_bank.TryGetValue(cue, out var stream))
            return;

        var p = _players[_nextPlayer];
        _nextPlayer = (_nextPlayer + 1) % _players.Count;
        p.Stream = stream;
        p.Play();
    }

    private void BuildSoundBank()
    {
        _bank[SoundCue.Step] = Synthesize(0.08f, (t, rng) =>
            MathF.Sin(2f * MathF.PI * 120f * t) * MathF.Exp(-t * 38f) * 0.45f + NextNoise(rng) * 0.15f * MathF.Exp(-t * 50f));

        _bank[SoundCue.Shot] = Synthesize(0.20f, (t, rng) =>
        {
            float freq = Mathf.Lerp(950f, 180f, MathF.Min(1f, t / 0.15f));
            return (MathF.Sin(2f * MathF.PI * freq * t) * 0.6f + NextNoise(rng) * 0.4f) * MathF.Exp(-t * 16f);
        });

        _bank[SoundCue.Dig] = Synthesize(0.18f, (t, rng) =>
            (NextNoise(rng) * 0.65f + MathF.Sin(2f * MathF.PI * 110f * t) * 0.45f) * MathF.Exp(-t * 18f));

        _bank[SoundCue.Raise] = Synthesize(0.28f, (t, rng) =>
        {
            float freq = Mathf.Lerp(90f, 210f, MathF.Min(1f, t / 0.25f));
            return (MathF.Sin(2f * MathF.PI * freq * t) * 0.7f + NextNoise(rng) * 0.25f) * (1f - t / 0.28f);
        });

        _bank[SoundCue.Blast] = Synthesize(0.45f, (t, rng) =>
        {
            float boom = MathF.Sin(2f * MathF.PI * Mathf.Lerp(110f, 34f, MathF.Min(1f, t / 0.35f)) * t);
            return (boom * 0.65f + NextNoise(rng) * 0.55f) * MathF.Exp(-t * 5.5f);
        });

        _bank[SoundCue.Cut] = Synthesize(0.16f, (t, rng) =>
        {
            float slice = MathF.Sin(2f * MathF.PI * Mathf.Lerp(1600f, 420f, MathF.Min(1f, t / 0.14f)) * t);
            return (slice * 0.7f + NextNoise(rng) * 0.25f) * MathF.Exp(-t * 20f);
        });

        _bank[SoundCue.Collapse] = Synthesize(0.50f, (t, rng) =>
            (MathF.Sin(2f * MathF.PI * 52f * t) * 0.7f + NextNoise(rng) * 0.5f) * MathF.Exp(-t * 4.5f));

        _bank[SoundCue.WaterSplash] = Synthesize(0.32f, (t, rng) =>
            NextNoise(rng) * (0.4f + 0.4f * MathF.Sin(2f * MathF.PI * 14f * t)) * MathF.Exp(-t * 7f));

        _bank[SoundCue.Freeze] = Synthesize(0.30f, (t, _) =>
        {
            float c1 = MathF.Sin(2f * MathF.PI * 1320f * t);
            float c2 = MathF.Sin(2f * MathF.PI * 1760f * t);
            return (c1 + c2) * 0.35f * MathF.Exp(-t * 9f);
        });

        _bank[SoundCue.Ignite] = Synthesize(0.28f, (t, rng) =>
            NextNoise(rng) * (0.5f + 0.5f * MathF.Sin(2f * MathF.PI * 22f * t)) * MathF.Exp(-t * 8f));

        _bank[SoundCue.Shock] = Synthesize(0.26f, (t, rng) =>
        {
            float zap = MathF.Sign(MathF.Sin(2f * MathF.PI * (640f + 220f * MathF.Sin(40f * t)) * t));
            return (zap * 0.45f + NextNoise(rng) * 0.35f) * MathF.Exp(-t * 10f);
        });

        _bank[SoundCue.Push] = Synthesize(0.16f, (t, rng) =>
            (MathF.Sin(2f * MathF.PI * 140f * t) * 0.7f + NextNoise(rng) * 0.3f) * MathF.Exp(-t * 22f));

        _bank[SoundCue.UiClick] = Synthesize(0.045f, (t, _) =>
            MathF.Sin(2f * MathF.PI * 880f * t) * MathF.Exp(-t * 60f) * 0.35f);

        _bank[SoundCue.Victory] = Synthesize(0.60f, (t, _) =>
        {
            float f = t < 0.18f ? 523.25f : (t < 0.36f ? 659.25f : 783.99f);
            return MathF.Sin(2f * MathF.PI * f * t) * 0.55f * MathF.Exp(-t * 2.5f);
        });

        _bank[SoundCue.Defeat] = Synthesize(0.55f, (t, _) =>
        {
            float f = t < 0.25f ? 293.66f : 220.0f;
            return MathF.Sin(2f * MathF.PI * f * t) * 0.55f * MathF.Exp(-t * 3.0f);
        });

        _bank[SoundCue.Overwatch] = Synthesize(0.22f, (t, _) =>
            (MathF.Sin(2f * MathF.PI * 740f * t) + 0.5f * MathF.Sin(2f * MathF.PI * 1110f * t)) * 0.35f * MathF.Exp(-t * 14f));

        _bank[SoundCue.SpringTrap] = Synthesize(0.18f, (t, rng) =>
            (MathF.Sin(2f * MathF.PI * 980f * t) * 0.45f + NextNoise(rng) * 0.45f) * MathF.Exp(-t * 22f));

        _bank[SoundCue.Reinforce] = Synthesize(0.32f, (t, _) =>
            (MathF.Sin(2f * MathF.PI * Mathf.Lerp(260f, 520f, MathF.Min(1f, t / 0.28f)) * t) * 0.55f) * MathF.Exp(-t * 7f));

        _bank[SoundCue.Tremor] = Synthesize(0.48f, (t, rng) =>
            (MathF.Sin(2f * MathF.PI * 46f * t) * 0.75f + NextNoise(rng) * 0.4f) * MathF.Exp(-t * 4.5f));

        _bank[SoundCue.PhaseSwap] = Synthesize(0.28f, (t, _) =>
        {
            float f = Mathf.Lerp(420f, 1280f, MathF.Min(1f, t / 0.22f));
            return MathF.Sin(2f * MathF.PI * f * t) * 0.45f * MathF.Exp(-t * 10f);
        });

        _bank[SoundCue.BossStagger] = Synthesize(0.52f, (t, rng) =>
            (MathF.Sin(2f * MathF.PI * Mathf.Lerp(180f, 65f, MathF.Min(1f, t / 0.45f)) * t) * 0.7f + NextNoise(rng) * 0.35f) * MathF.Exp(-t * 4f));

        _bank[SoundCue.RubbleShatter] = Synthesize(0.36f, (t, rng) =>
            (NextNoise(rng) * 0.70f + MathF.Sin(2f * MathF.PI * 150f * t) * 0.35f) * MathF.Exp(-t * 8f));
    }

    private static AudioStreamWav SynthesizeAmbientWind() =>
        SynthesizeLoop(2.0f, (t, rng) =>
        {
            float mod = 0.5f + 0.5f * MathF.Sin(2f * MathF.PI * 0.5f * t);
            return NextNoise(rng) * 0.14f * mod + MathF.Sin(2f * MathF.PI * 95f * t) * 0.03f;
        });

    private static AudioStreamWav SynthesizeAmbientWater() =>
        SynthesizeLoop(2.0f, (t, rng) =>
        {
            float wave = 0.45f + 0.45f * MathF.Sin(2f * MathF.PI * 1.0f * t);
            return NextNoise(rng) * 0.12f * wave;
        });

    private static AudioStreamWav SynthesizeAmbientFire() =>
        SynthesizeLoop(2.0f, (t, rng) =>
        {
            float crackle = rng.NextDouble() > 0.985 ? NextNoise(rng) * 0.45f : NextNoise(rng) * 0.08f;
            return crackle * (0.65f + 0.35f * MathF.Sin(2f * MathF.PI * 3.0f * t));
        });

    private static AudioStreamWav SynthesizeLoop(float durationSec, Func<float, Random, float> sampleFn)
    {
        var wav = Synthesize(durationSec, (t, rng) =>
        {
            float edge = MathF.Min(t / 0.08f, MathF.Min((durationSec - t) / 0.08f, 1.0f));
            return sampleFn(t, rng) * Math.Clamp(edge, 0f, 1f);
        });
        wav.LoopMode = AudioStreamWav.LoopModeEnum.Forward;
        wav.LoopBegin = 0;
        wav.LoopEnd = wav.Data.Length / 2;
        return wav;
    }

    private static float NextNoise(Random rng) => (float)(rng.NextDouble() * 2.0 - 1.0);

    private static AudioStreamWav Synthesize(float durationSec, Func<float, Random, float> sampleFn)
    {
        int count = Math.Max(64, (int)(SampleRate * durationSec));
        byte[] pcm = new byte[count * 2];
        var rng = new Random(count * 31);

        for (int i = 0; i < count; i++)
        {
            float t = (float)i / SampleRate;
            float s = Math.Clamp(sampleFn(t, rng), -1f, 1f);
            short v = (short)(s * 32767f);
            pcm[i * 2] = (byte)(v & 0xFF);
            pcm[i * 2 + 1] = (byte)((v >> 8) & 0xFF);
        }

        return new AudioStreamWav
        {
            Format = AudioStreamWav.FormatEnum.Format16Bits,
            MixRate = SampleRate,
            Stereo = false,
            Data = pcm
        };
    }
}
