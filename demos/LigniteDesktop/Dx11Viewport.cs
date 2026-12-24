using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Numerics;
using System.Runtime.InteropServices;
using System.Threading.Tasks;
using System.Windows;
using System.Windows.Interop;
using System.Windows.Media;
using G3Demos.Demos;
using Vortice.D3DCompiler;
using Vortice.Direct3D;
using Vortice.Direct3D11;
using Vortice.DXGI;
using Vortice.Mathematics;

namespace LigniteDesktop
{
    public readonly struct OverlayRod
    {
        public readonly Vector3 A, B; public readonly float Width; public readonly Vector3 Color;
        public OverlayRod(Vector3 a, Vector3 b, float width, Vector3 color) { A = a; B = b; Width = width; Color = color; }
    }

    public readonly struct OverlayBox
    {
        public readonly Vector3 Center, Size, Color;
        public OverlayBox(Vector3 center, Vector3 size, Vector3 color) { Center = center; Size = size; Color = color; }
    }

    public readonly struct OverlaySector
    {
        public readonly Vector2 Pivot;
        public readonly float Axis, Lo, Hi, RIn, ROut, FloorZ, MaxWindow, TanBatter;
        public readonly Vector3 Color;
        public OverlaySector(Vector2 pivot, float axis, float lo, float hi, float rIn, float rOut, float floorZ, float maxWindow, float tanBatter, Vector3 color)
        {
            Pivot = pivot; Axis = axis; Lo = lo; Hi = hi; RIn = rIn; ROut = rOut;
            FloorZ = floorZ; MaxWindow = maxWindow; TanBatter = tanBatter; Color = color;
        }
    }

    public readonly struct ExcavatorPose
    {
        public readonly Vector2 Pos; public readonly double Z;
        public readonly float Yaw, BoomSlew, BoomPitch, WheelSpin;
        public readonly bool IsCutting;
        public ExcavatorPose(Vector2 pos, double z, float yaw, float boomSlew, float boomPitch, float wheelSpin, bool isCutting = true)
        {
            Pos = pos; Z = z; Yaw = yaw; BoomSlew = boomSlew; BoomPitch = boomPitch; WheelSpin = wheelSpin; IsCutting = isCutting;
        }
    }

    public readonly struct SpreaderPose
    {
        public readonly Vector2 Pos; public readonly double Z;
        public readonly float Yaw, BoomSlew, BoomPitch;
        public readonly Vector2 BswPos; public readonly double BswZ; public readonly float BswHeading;
        public SpreaderPose(Vector2 pos, double z, float yaw, float boomSlew, float boomPitch, Vector2 bswPos, double bswZ, float bswHeading)
        {
            Pos = pos; Z = z; Yaw = yaw; BoomSlew = boomSlew; BoomPitch = boomPitch; BswPos = bswPos; BswZ = bswZ; BswHeading = bswHeading;
        }
    }

    public readonly struct HopperPose
    {
        public readonly Vector2 Pos; public readonly double Z; public readonly float Heading;
        public HopperPose(Vector2 pos, double z, float heading) { Pos = pos; Z = z; Heading = heading; }
    }

    public readonly struct BridgePose
    {
        public readonly Vector3 Start, End;
        public BridgePose(Vector3 start, Vector3 end) { Start = start; End = end; }
    }

    /// <summary>
    /// Parametric geometric dimensions for the procedural open-pit spreader (Absetzer) and its bandwagon (BSW).
    /// Pure visual specification — does not alter <see cref="SpreaderPose"/> or <see cref="SpreaderAgent"/> simulation state.
    /// </summary>
    public sealed class SpreaderModelSpec
    {
        public static readonly SpreaderModelSpec Default = new SpreaderModelSpec();

        public float BoomLengthM { get; init; } = (float)SpreaderAgent.BoomLengthM;
        public float CounterweightBoomLengthM { get; init; } = 36f;
        public float TowerHeightM { get; init; } = 52f;
        public float TrackGaugeM { get; init; } = 23f;
        public float BoomPivotX { get; init; } = 4f;
        public float BoomPivotZ { get; init; } = 17f;
        public int BoomTrussBays { get; init; } = 14;
        public float DischargePulleyRadiusM { get; init; } = 1.65f;
        public float BswRampLengthM { get; init; } = 24f;
    }

    public enum ViewportCameraMode
    {
        Orbit = 0,
        Cab = 1,
        Chase = 2
    }

    public readonly struct FramePerfSummary
    {
        public readonly int Fps;
        public readonly int Width;
        public readonly int Height;
        public readonly double GapP50Ms, GapP95Ms, GapMaxMs;
        public readonly double CpuP50Ms, CpuP95Ms, CpuMaxMs;
        public readonly double TickP50Ms, TickP95Ms, TickMaxMs;
        public readonly double DrawP50Ms, DrawP95Ms, DrawMaxMs;
        public readonly double PresentP50Ms, PresentP95Ms, PresentMaxMs;
        public readonly double AtlasMaxMs;
        public readonly int SpikeCount;

        public FramePerfSummary(
            int fps, int w, int h,
            double gapP50, double gapP95, double gapMax,
            double cpuP50, double cpuP95, double cpuMax,
            double tickP50, double tickP95, double tickMax,
            double drawP50, double drawP95, double drawMax,
            double presP50, double presP95, double presMax,
            double atlasMax, int spikes)
        {
            Fps = fps; Width = w; Height = h;
            GapP50Ms = gapP50; GapP95Ms = gapP95; GapMaxMs = gapMax;
            CpuP50Ms = cpuP50; CpuP95Ms = cpuP95; CpuMaxMs = cpuMax;
            TickP50Ms = tickP50; TickP95Ms = tickP95; TickMaxMs = tickMax;
            DrawP50Ms = drawP50; DrawP95Ms = drawP95; DrawMaxMs = drawMax;
            PresentP50Ms = presP50; PresentP95Ms = presP95; PresentMaxMs = presMax;
            AtlasMaxMs = atlasMax; SpikeCount = spikes;
        }
    }

    public struct SwingSeg
    {
        public float SlewFrom, SlewTo, PitchFrom, PitchTo, Seconds;
        public bool Cutting;
    }

    /// <summary>
    /// Native DirectX 11 Win32 HwndHost viewport: 1 m NRW DGM1 tiles rendered by a GPU clipmap (Texture2DArray R16_UNORM, manual bilinear Load across tile borders),
    /// the articulated Bagger 288 / 293 in true metres standing tilted on the real ground, route / plan overlay, and time-scaled drive and swing animation.
    /// </summary>
    public sealed class Dx11Viewport : HwndHost
    {
        [StructLayout(LayoutKind.Sequential)]
        struct VertexPNColor { public Vector3 Pos; public Vector3 Normal; public Vector3 Color; }

        [StructLayout(LayoutKind.Sequential)]
        struct VertexPNUV { public Vector3 Pos; public Vector3 Normal; public Vector2 UV; }

        [StructLayout(LayoutKind.Sequential)]
        struct TerrainCB
        {
            public Matrix4x4 ViewProj;
            public Matrix4x4 LightViewProj;
            public Vector4 CamPos;      // xyz = camPos, w = zMin
            public Vector4 RingOrigin;  // xy = snapped origin, z = stepMetres, w = zMax
            public Vector4 TileMeta;    // x = tilesX, y = tilesY, z = tileSize (1000), w = zRef
            public Vector4 SunDir;      // xyz = sun dir, w = fogDist
            public Vector4 GeoDip;      // xy = dip slope (NW), zw = pit centre (x, y)
            public Vector4 ViewMeta;    // x = viewMode, y = shadowStrength, z = aoShadowEnabled, w = reserved
            public Vector4 OrthoMeta;   // photo window: x = first tile x, y = first tile y, z = tiles x, w = tiles y
            public Vector4 TexMeta;     // x = aerial photo on, y = CC0 materials on
        }

        [StructLayout(LayoutKind.Sequential)]
        struct MeshCB
        {
            public Matrix4x4 WorldViewProj;
            public Matrix4x4 World;
            public Matrix4x4 LightViewProj;
            public Vector4 SunDir;       // xyz = sun dir, w = alpha (0 => 1)
            public Vector4 ShadowParams; // x = shadowStrength, y = beltAnimTime, z = fogDist, w = aoShadowEnabled
            public Vector4 CamPos;       // xyz = camPos, w = zRef
        }

        [StructLayout(LayoutKind.Sequential)]
        struct CutAtlasCB
        {
            public Matrix4x4 ViewProj;
            public Matrix4x4 LightViewProj;
            public Vector4 CamPos;      // xyz = camPos, w = zMin
            public Vector4 TileMeta;    // x = tilesX, y = tilesY, z = tileSize, w = zRef
            public Vector4 SunDir;      // xyz = sun dir, w = fogDist
            public Vector4 GeoDip;      // xy = dip slope (NW), zw = pit centre (x, y)
            public Vector4 ViewMeta;    // x = viewMode, y = shadowStrength, z = aoShadowEnabled, w = zMax
            public Vector4 TexMeta;     // x = aerial photo on (unused here), y = CC0 materials on
        }

        [StructLayout(LayoutKind.Sequential)]
        struct ShadowCB { public Matrix4x4 LightWorldViewProj; }

        const int ShadowMapSize = 2048;

        internal const string ShadowHlsl = @"
cbuffer ShadowCB : register(b0)
{
    float4x4 LightWorldViewProj;
};

struct VSIn {
    float3 Pos : POSITION;
    float3 Normal : NORMAL;
    float3 Color : COLOR;
};

float4 VSMain(VSIn i) : SV_POSITION
{
    return mul(float4(i.Pos, 1.0), LightWorldViewProj);
}
";

        internal const string TexturesHlsl = @"
Texture2DArray<float4> OrthoTex : register(t4);   // aerial photo of untouched ground, one 1024^2 slice per 1 km tile, alpha 0 = no photo
Texture2DArray<float4> MatTex : register(t5);     // CC0 colour maps: 0 sand, 1 gravel, 2 soil, 3 clay, 4 coal
SamplerState TexSampler : register(s1);           // linear, wrap, anisotropic

// material (layer of MatTex) of a depth below the regional reference horizon: the same classes as the strata colours
int MatLayerForDepth(float depth)
{
    if (depth < 15.0) return 2;
    if (depth < 30.0) return 1;
    if (depth < 48.0) return 0;
    if (depth < 62.0) return 3;
    if (depth < 85.0) return 0;
    if (depth < 100.0) return 3;
    if (depth < 125.0) return 1;
    if (depth < 150.0) return 3;
    if (depth < 180.0) return 0;
    if (depth < 200.0) return 3;
    if (depth < 235.0) return 0;
    if (depth < 260.0) return 3;
    if (depth < 300.0) return 2;
    if (depth < 330.0) return 0;
    if (depth < 347.0) return 3;
    if (depth < 372.0) return 4;
    if (depth < 376.0) return 3;
    if (depth < 417.0) return 4;
    return 0;
}

// triplanar sample: no UV maps, so it works on every dug mesh
float3 MatTriplanar(int layer, float3 wp, float3 n, float scale)
{
    float3 w = pow(abs(n), 4.0);
    w /= max(w.x + w.y + w.z, 1e-4);
    float3 p = wp * scale;
    float3 cx = MatTex.Sample(TexSampler, float3(p.y, p.z, layer)).rgb;
    float3 cy = MatTex.Sample(TexSampler, float3(p.x, p.z, layer)).rgb;
    float3 cz = MatTex.Sample(TexSampler, float3(p.x, p.y, layer)).rgb;
    return cx * w.x + cy * w.y + cz * w.z;
}

// relative brightness and detail of a material at a point (about 1 on average): keeps the strata colour, adds the grain; two scales hide the repeat
float3 MatDetail(int layer, float3 wp, float3 n, float dist)
{
    float3 avg = max(MatTex.SampleLevel(TexSampler, float3(0.5, 0.5, layer), 10.0).rgb, 0.03);
    float3 nearC = MatTriplanar(layer, wp, n, 0.40) / avg;
    float3 farC = MatTriplanar(layer, wp + float3(37.0, 11.0, 5.0), n, 0.057) / avg;
    float3 m = clamp(nearC * 0.6 + farC * 0.4, 0.35, 2.0);
    return lerp(m, float3(1.0, 1.0, 1.0), saturate((dist - 500.0) / 1500.0));
}

// aerial photo at a world position; alpha 0 where there is none (outside the window or the tile failed to load)
float4 SampleOrtho(float2 wp, float4 meta, float tileSize)
{
    float2 t = wp / tileSize;
    float2 ti = floor(t);
    float2 f = t - ti;
    float sx = ti.x - meta.x;
    float sy = ti.y - meta.y;
    float inside = (sx >= 0.0 && sy >= 0.0 && sx < meta.z && sy < meta.w) ? 1.0 : 0.0;
    float slice = clamp(sy, 0.0, max(meta.w - 1.0, 0.0)) * meta.z + clamp(sx, 0.0, max(meta.z - 1.0, 0.0));
    float2 uv = float2(f.x, 1.0 - f.y);
    uv = clamp(uv, 0.5 / 1024.0, 1.0 - 0.5 / 1024.0);   // texel centres: no bleed between tiles
    float2 dx = ddx(t);
    float2 dy = ddy(t);
    float4 c = OrthoTex.SampleGrad(TexSampler, float3(uv, slice), float2(dx.x, -dx.y), float2(dy.x, -dy.y));
    return float4(c.rgb, c.a * inside);
}
";

        internal const string TerrainHlsl = TexturesHlsl + @"
cbuffer TerrainCB : register(b0)
{
    float4x4 ViewProj;
    float4x4 LightViewProj;
    float4 CamPos;
    float4 RingOrigin;
    float4 TileMeta;
    float4 SunDir;
    float4 GeoDip;
    float4 ViewMeta;
    float4 OrthoMeta;
    float4 TexMeta;
};

Texture2DArray<float> HeightTiles : register(t0);
Texture2D<float> ShadowMap : register(t1);
Texture2DArray<float> DeltaTiles : register(t2);   // height change since the original DGM, R16_SNORM: value * (zMax - zMin) metres
Texture2D<float> ClipMask : register(t6);          // optional OSM pit boundary clip mask (R8_UNorm, 1 inside, 0 outside)

struct VSIn { float2 GridPos : POSITION; };
struct PSIn {
    float4 Pos : SV_POSITION;
    float3 WorldPos : TEXCOORD0;
    float3 Normal : TEXCOORD1;
};

static const float2 AoDirs[8] = {
    float2( 1.0,  0.0), float2(-1.0,  0.0),
    float2( 0.0,  1.0), float2( 0.0, -1.0),
    float2( 0.70710678,  0.70710678), float2(-0.70710678,  0.70710678),
    float2( 0.70710678, -0.70710678), float2(-0.70710678, -0.70710678)
};

static const float SelfShadowSteps[9] = { 10.0, 22.0, 40.0, 68.0, 108.0, 165.0, 240.0, 340.0, 470.0 };

uint LoadRaw(int2 g)
{
    int ts = (int)TileMeta.z;
    int maxX = (int)TileMeta.x * ts - 1;
    int maxY = (int)TileMeta.y * ts - 1;
    g = clamp(g, int2(0, 0), int2(maxX, maxY));
    int tx = g.x / ts;
    int ty = g.y / ts;
    int lx = g.x - tx * ts;
    int row = ts - 1 - (g.y - ty * ts);
    return (uint)round(HeightTiles.Load(int4(lx, row, ty * (int)TileMeta.x + tx, 0)) * 65535.0);
}

float LoadDelta(int2 g)
{
    int ts = (int)TileMeta.z;
    int maxX = (int)TileMeta.x * ts - 1;
    int maxY = (int)TileMeta.y * ts - 1;
    g = clamp(g, int2(0, 0), int2(maxX, maxY));
    int tx = g.x / ts;
    int ty = g.y / ts;
    int lx = g.x - tx * ts;
    int row = ts - 1 - (g.y - ty * ts);
    return DeltaTiles.Load(int4(lx, row, ty * (int)TileMeta.x + tx, 0)) * (RingOrigin.w - CamPos.w);
}

float LoadH(int2 g)
{
    return (float)(LoadRaw(g) >> 1) / 32767.0;   // bit 0 is the flag of cut / spoil ground
}

float LoadHMetres(float2 wp)
{
    return CamPos.w + LoadH((int2)floor(wp)) * (RingOrigin.w - CamPos.w);
}

float SampleDgm(float2 wp)
{
    float2 p = wp - 0.5;
    int2 i0 = (int2)floor(p);
    float2 f = p - (float2)i0;
    float h00 = LoadH(i0);
    float h10 = LoadH(i0 + int2(1, 0));
    float h01 = LoadH(i0 + int2(0, 1));
    float h11 = LoadH(i0 + int2(1, 1));
    float h = lerp(lerp(h00, h10, f.x), lerp(h01, h11, f.x), f.y);
    return CamPos.w + h * (RingOrigin.w - CamPos.w);
}

float Hash21(float2 p)
{
    p = frac(p * float2(123.34, 456.21));
    p += dot(p, p + 45.32);
    return frac(p.x * p.y);
}

float ValueNoise2(float2 p)
{
    float2 i = floor(p);
    float2 f = frac(p);
    float2 u = f * f * (3.0 - 2.0 * f);
    float a = Hash21(i);
    float b = Hash21(i + float2(1.0, 0.0));
    float c = Hash21(i + float2(0.0, 1.0));
    float d = Hash21(i + float2(1.0, 1.0));
    return lerp(lerp(a, b, u.x), lerp(c, d, u.x), u.y);
}

float Fbm2(float2 p)
{
    return 0.64 * ValueNoise2(p) + 0.36 * ValueNoise2(p * 2.13 + float2(17.3, 9.7));
}

PSIn VSMain(VSIn input)
{
    PSIn o;
    float2 wp = RingOrigin.xy + input.GridPos * RingOrigin.z;
    float z = SampleDgm(wp);
    float d = max(1.0, RingOrigin.z * 0.5);
    float zl = SampleDgm(wp - float2(d, 0));
    float zr = SampleDgm(wp + float2(d, 0));
    float zd = SampleDgm(wp - float2(0, d));
    float zu = SampleDgm(wp + float2(0, d));
    float3 n = normalize(float3(zl - zr, zd - zu, 2.0 * d));
    float bias = RingOrigin.z > 1.5 ? RingOrigin.z * 0.05 : 0.0;   // coarse rings sit slightly below the finer ring that overlaps them
    o.WorldPos = float3(wp, z);
    o.Normal = n;
    o.Pos = mul(float4(wp, z - bias, 1.0), ViewProj);
    return o;
}

float3 PitColor(float3 wp, float3 n, bool fresh, float dz)
{
    // 3D tilted geological horizon (NW regional dip + synthetic Erftsprung-style fault throw) matching DgmTileStore.LocalHorizonZRef
    float faultT = saturate(((wp.x - GeoDip.z) * 0.7 - (wp.y - GeoDip.w) * 0.7 - 1200.0) / 300.0);
    float zRefLocal = TileMeta.w + GeoDip.x * (wp.x - GeoDip.z) + GeoDip.y * (wp.y - GeoDip.w) - 25.0 * faultT;
    float depth = zRefLocal - wp.z;

    float macroNoise = Fbm2(wp.xy * 0.0075);
    float microFlat = Fbm2(wp.xy * 0.095);
    float microSlope = Fbm2(float2((wp.x + wp.y) * 0.065, wp.z * 0.28));
    float slopeWeight = saturate((0.96 - n.z) * 4.0);
    float spoilBlend = saturate((dz - 0.15) / 0.45);
    bool isGrass = (depth < 25.0 && n.z >= 0.92 && spoilBlend < 0.01 && !fresh);   // no meadow on dug ground

    float3 c;
    if (isGrass) {
        float meadow = saturate(depth * 0.04);
        float3 grassA = lerp(float3(0.33, 0.40, 0.20), float3(0.26, 0.34, 0.17), meadow);
        float3 grassB = lerp(float3(0.39, 0.44, 0.23), float3(0.22, 0.30, 0.15), meadow);
        c = lerp(grassA, grassB, macroNoise);
    }
    else if (depth < 0.0)  c = float3(0.50, 0.44, 0.30);                                              // steep dump faces
    else if (depth < 4.0)  c = float3(0.50, 0.40, 0.26);                                              // top soil
    else if (depth < 15.0) c = float3(0.78, 0.66, 0.42);                                              // loess
    else if (depth < 30.0) c = float3(0.88, 0.82, 0.60);                                              // gravel
    else if (depth < 48.0) c = float3(0.92, 0.88, 0.71);                                              // white sand
    else if (depth < 62.0) c = float3(0.52, 0.55, 0.58);                                              // grey clay
    else if (depth < 85.0) c = float3(0.85, 0.78, 0.56);                                              // sand
    else if (depth < 100.0) c = float3(0.47, 0.35, 0.25);                                             // brown clay
    else if (depth < 125.0) c = float3(0.89, 0.83, 0.63);                                             // gravel and sand
    else if (depth < 150.0) c = float3(0.58, 0.58, 0.55);                                             // grey silt
    else if (depth < 180.0) c = float3(0.87, 0.79, 0.57);                                             // sand
    else if (depth < 200.0) c = float3(0.42, 0.31, 0.22);                                             // dark clay
    else if (depth < 235.0) c = float3(0.84, 0.77, 0.56);                                             // sand
    else if (depth < 260.0) c = float3(0.50, 0.46, 0.40);                                             // grey-brown clay
    else if (depth < 300.0) c = float3(0.62, 0.50, 0.34);
    else if (depth < 330.0) c = float3(0.86, 0.78, 0.56);
    else if (depth < 347.0) c = float3(0.55, 0.56, 0.58);
    else if (depth < 372.0) c = float3(0.068, 0.062, 0.056);                                          // Hauptfloez upper bench
    else if (depth < 376.0) c = float3(0.54, 0.50, 0.44);                                             // Zwischenmittel clay/sand parting
    else if (depth < 417.0) c = float3(0.068, 0.062, 0.056);                                          // Hauptfloez lower bench
    else c = float3(0.74, 0.68, 0.52);                                                                 // Liegendes sand/clay below seam

    // Sedimentary bedding ripples only on exposed rock/soil strata (not on grass fields or dumped spoil)
    float bedding = 1.0;
    if (!isGrass) {
        float warp = (macroNoise - 0.5) * 1.8;
        float fineBed = 0.945 + 0.055 * sin((depth + warp) * 2.05);
        float rill = 0.96 + 0.08 * ValueNoise2(float2((wp.x - wp.y) * 0.14, wp.z * 0.04));
        bedding = lerp(0.97 + 0.03 * sin((depth + warp) * 1.4), fineBed * rill, slopeWeight);
    }

    if (ViewMeta.x > 0.5 && ViewMeta.x < 1.5) {
        // Deposit / Coal-seam overburden thickness mode
        float ob = 347.0 - depth;
        float iso = abs(frac(ob / 25.0) - 0.5);
        float lineMask = smoothstep(0.03, 0.08, iso);
        if (depth >= 347.0 && depth < 372.0 || depth >= 376.0 && depth < 417.0)
            c = float3(0.08, 0.08, 0.10) + float3(0.25, 0.18, 0.02) * (1.0 - lineMask);
        else if (depth >= 372.0 && depth < 376.0)
            c = float3(0.25, 0.75, 0.85);
        else if (depth >= 417.0)
            c = float3(0.42, 0.36, 0.30);
        else {
            float t = saturate(ob / 347.0);
            float3 shallow = float3(0.95, 0.65, 0.12);
            float3 mid = float3(0.22, 0.62, 0.68);
            float3 deep = float3(0.18, 0.26, 0.48);
            c = t < 0.4 ? lerp(shallow, mid, t / 0.4) : lerp(mid, deep, (t - 0.4) / 0.6);
            c *= 0.65 + 0.35 * lineMask;
        }
        if (faultT > 0.05 && faultT < 0.95) c = lerp(c, float3(0.95, 0.25, 0.25), 0.75);
        bedding = 1.0;
    }

    // Dumped spoil (Kippenmaterial, dz > +0.15 m): homogenized sandy-loamy overburden, never painted with virgin geological strata or coal bands
    if (spoilBlend > 0.001) {
        float3 spoilFlat = float3(0.75, 0.64, 0.45);
        float3 spoilSlope = float3(0.64, 0.52, 0.35);
        float3 spoilCol = lerp(spoilSlope, spoilFlat, smoothstep(0.86, 0.97, n.z));
        spoilCol *= 0.91 + 0.18 * lerp(microFlat, microSlope, slopeWeight);
        c = lerp(c * bedding, spoilCol, spoilBlend);
        bedding = 1.0;
    } else if (fresh) {
        // Freshly excavated face: a little fresher, true strata colours. No groove lines: on the nearly level cut floor they ran as wavy ripples.
        c = saturate(lerp(c, float3(0.84, 0.70, 0.48), 0.18) * 1.04) * 0.95;
        bedding = 1.0;
    }

    if (ViewMeta.x >= 1.5 && ViewMeta.x < 2.5) {
        // Crisp 20 m elevation / bedding contours
        float cz = abs(frac(wp.z / 20.0) - 0.5);
        float cMask = smoothstep(0.025, 0.06, cz);
        c *= 0.55 + 0.45 * cMask;
    }

    // Smooth triplanar micro-variation (no 4x4 m blocky checkerboard)
    float detail = isGrass
        ? (0.93 + 0.14 * ValueNoise2(wp.xy * 0.055))
        : (0.93 + 0.14 * lerp(microFlat, microSlope, slopeWeight));
    return c * bedding * detail;
}

void ComputeTerrainAoAndCrest(float3 wp, out float ao, out float crest)
{
    float occNear = 0.0;
    float occFar = 0.0;
    float sumCardinal = 0.0;

    [unroll]
    for (int k = 0; k < 8; ++k) {
        float2 d = AoDirs[k];
        float hNear = LoadHMetres(wp.xy + d * 6.5);
        float dhNear = hNear - wp.z;
        occNear += saturate(dhNear * rsqrt(dhNear * dhNear + 42.25));
        if (k < 4) sumCardinal += hNear;

        float hFar = LoadHMetres(wp.xy + d * 30.0);
        float dhFar = hFar - wp.z;
        occFar += saturate(dhFar * rsqrt(dhFar * dhFar + 900.0));
    }

    float occ = saturate((occNear * 0.125) * 0.58 + (occFar * 0.125) * 0.56);
    ao = 1.0 - occ * 0.54;

    // Bench crest (convex, lap < 0) vs. toe (concave, lap > 0) curvature cue
    float lap = sumCardinal * 0.25 - wp.z;
    crest = clamp(-lap * 0.065, -0.075, 0.075);
}

float ComputeTerrainSelfShadow(float3 wp, float3 sunDir)
{
    float horizLen = max(0.05, length(sunDir.xy));
    float2 sunXY = sunDir.xy / horizLen;
    float sunSlope = sunDir.z / horizLen;
    float shadow = 1.0;

    [unroll]
    for (int k = 0; k < 9; ++k) {
        float dist = SelfShadowSteps[k];
        float rayZ = wp.z + dist * sunSlope;
        float terrainZ = LoadHMetres(wp.xy + sunXY * dist);
        float penumbra = max(2.4, dist * 0.085);
        float vis = smoothstep(-penumbra * 0.35, penumbra, rayZ - terrainZ);
        shadow = min(shadow, vis);
    }
    return shadow;
}

float SampleShadow(float3 wp, float4x4 lightVP, float strength)
{
    if (strength <= 0.01) return 1.0;
    float4 lp = mul(float4(wp, 1.0), lightVP);
    float2 uv = lp.xy * float2(0.5, -0.5) + 0.5;
    float z = lp.z / max(1e-5, lp.w);
    if (uv.x <= 0.01 || uv.x >= 0.99 || uv.y <= 0.01 || uv.y >= 0.99 || z <= 0.0 || z >= 1.0)
        return 1.0;
    float fade = saturate(min(min(uv.x, 1.0 - uv.x), min(uv.y, 1.0 - uv.y)) * 16.0);
    int2 c = int2(uv * 2048.0);
    float bias = 0.0018;
    float lit = 0.0;
    [unroll]
    for (int dy = -1; dy <= 1; ++dy) {
        [unroll]
        for (int dx = -1; dx <= 1; ++dx) {
            float d = ShadowMap.Load(int3(clamp(c + int2(dx, dy), int2(0, 0), int2(2047, 2047)), 0));
            lit += (z - bias <= d) ? 1.0 : 0.0;
        }
    }
    lit /= 9.0;
    return lerp(1.0, lerp(1.0 - strength, 1.0, lit), fade);
}

// Aerial photo on untouched ground (blended out where the simulation cut or filled: the photo shows the old state there) and CC0 grain on top
float3 ApplyTerrainTextures(float3 albedo, float3 wp, float3 n, bool fresh, float dz)
{
    float faultT = saturate(((wp.x - GeoDip.z) * 0.7 - (wp.y - GeoDip.w) * 0.7 - 1200.0) / 300.0);
    float depth = TileMeta.w + GeoDip.x * (wp.x - GeoDip.z) + GeoDip.y * (wp.y - GeoDip.w) - 25.0 * faultT - wp.z;
    float dist = length(wp - CamPos.xyz);
    bool spoil = dz > 0.15;
    bool flatGrass = depth < 25.0 && n.z >= 0.92 && !spoil && !fresh;
    int layer = (spoil || flatGrass) ? 2 : MatLayerForDepth(depth);

    float4 photo = SampleOrtho(wp.xy, OrthoMeta, TileMeta.z);
    float untouched = fresh ? 0.0 : (1.0 - saturate((abs(dz) - 0.05) / 0.30));
    float w = photo.a * untouched * TexMeta.x;
    float3 c = lerp(albedo, photo.rgb, w);

    float3 m = MatDetail(layer, wp, n, dist);
    if (TexMeta.z > 0.5 && TexMeta.y > 0.5) {
        // Aerial-derived materials: apply real Hambach sediment albedo + multi-scale grain on exposed strata, cuts and dumps (keep green grass tint on flat topsoil)
        float3 matNear = MatTriplanar(layer, wp, n, 0.32);
        float3 matFar = MatTriplanar(layer, wp + float3(29.0, 17.0, 7.0), n, 0.055);
        float3 matCol = matNear * 0.50 + matFar * 0.50;
        float blendAmt = flatGrass ? 0.22 : 0.85;
        float3 dug = lerp(albedo * m, matCol, blendAmt);
        return lerp(dug, photo.rgb * lerp(float3(1.0, 1.0, 1.0), m, 0.25), w);
    }
    float k = TexMeta.y * lerp(0.85, 0.30, w);
    return c * lerp(float3(1.0, 1.0, 1.0), m, k);
}

cbuffer CutPlaneCB : register(b1)
{
    float4 CutPlane;    // xy = normal towards the hidden side, z = offset, w = on
};

float4 PSMain(PSIn input) : SV_TARGET
{
    if (CutPlane.w > 0.5 && dot(input.WorldPos.xy, CutPlane.xy) > CutPlane.z) discard;
    if (TexMeta.w > 0.5) {
        float2 cUV = input.WorldPos.xy / (TileMeta.xy * TileMeta.z);
        if (cUV.x < 0.0 || cUV.x > 1.0 || cUV.y < 0.0 || cUV.y > 1.0) discard;
        // Clamp half-texel inward so Wrap-mode TexSampler never bleeds across opposite domain edges
        float2 cUVClamped = clamp(cUV, float2(0.5 / 1024.0, 0.5 / 1024.0), float2(1.0 - 0.5 / 1024.0, 1.0 - 0.5 / 1024.0));
        if (ClipMask.SampleLevel(TexSampler, cUVClamped, 0) < 0.5) discard;
    }
    float3 n = normalize(input.Normal);
    float3 sunDir = normalize(SunDir.xyz);
    int2 cell = int2(floor(input.WorldPos.xy));
    bool fresh = (LoadRaw(cell) & 1u) != 0u;
    float dz = LoadDelta(cell);
    float3 albedo = PitColor(input.WorldPos, n, fresh, dz);
    if (ViewMeta.x < 0.5 && (TexMeta.x > 0.5 || TexMeta.y > 0.5))
        albedo = ApplyTerrainTextures(albedo, input.WorldPos, n, fresh, dz);

    bool diagnosticMode = (ViewMeta.x > 2.5);
    if (ViewMeta.x > 2.5 && ViewMeta.x < 3.5) {
        // cut / fill difference to the original DGM: cut (lowered) warm, fill (raised) blue, untouched ground grey
        float t = saturate(sqrt(abs(dz) / 30.0));
        float3 grey = float3(dot(albedo, float3(0.3, 0.59, 0.11)).xxx) * 0.8 + 0.1;
        float3 hot = dz < 0.0 ? float3(0.95, 0.35, 0.10) : float3(0.15, 0.45, 0.95);
        albedo = abs(dz) < 0.05 ? grey : lerp(float3(0.95, 0.92, 0.55), hot, t);
        float iso = abs(frac(dz / 5.0) - 0.5);
        if (abs(dz) >= 0.05) albedo *= 0.75 + 0.25 * smoothstep(0.03, 0.08, iso);   // 5 m difference lines
    } else if (ViewMeta.x >= 3.5) {
        // slope angle classes: crawler <= 6, conveyor <= 16, dump <= 22, <= 35 steep, above oversteep
        float deg = degrees(acos(saturate(n.z)));
        albedo = deg <= 6.0 ? float3(0.20, 0.70, 0.30)
               : deg <= 16.0 ? float3(0.62, 0.80, 0.22)
               : deg <= 22.0 ? float3(0.95, 0.82, 0.15)
               : deg <= 35.0 ? float3(0.95, 0.52, 0.12)
               : float3(0.85, 0.15, 0.15);
    }

    float ndl = saturate(dot(n, sunDir));
    float shMachine = SampleShadow(input.WorldPos, LightViewProj, ViewMeta.y);
    float ao = 1.0;
    float crest = 0.0;
    float shTerrain = 1.0;
    if (ViewMeta.z > 0.5) {
        ComputeTerrainAoAndCrest(input.WorldPos, ao, crest);
        shTerrain = ComputeTerrainSelfShadow(input.WorldPos, sunDir);
    }

    float3 lit;
    if (diagnosticMode) {
        // Preserve exact neutral diagnostic colours (grey untouched ground in Cut/Fill, clear green in Slope classes)
        float diagAo = lerp(1.0, ao, 0.45);
        lit = albedo * (0.40 * diagAo + 0.66 * ndl * shMachine);
    } else {
        float sh = min(shMachine, lerp(1.0, shTerrain, 0.56));
        float hemi = 0.5 + 0.5 * n.z;
        float3 skyAmb = float3(0.68, 0.80, 0.94);
        float3 groundAmb = float3(0.45, 0.38, 0.30);
        float3 sunCol = float3(1.06, 1.01, 0.93);
        float3 backDir = normalize(float3(-sunDir.x, -sunDir.y, 0.45));
        float ndlBack = saturate(dot(n, backDir));

        float3 ambient = lerp(groundAmb, skyAmb, hemi) * 0.46 * ao;
        float3 direct = sunCol * (0.76 * ndl * sh + 0.09 * ndlBack * ao);
        lit = albedo * (1.0 + crest) * (ambient + direct);
        // Gentle highlight rolloff to keep bright sand benches detailed without crushing dark coal seams
        lit = lit * (1.0 + lit * 0.08) / (1.0 + lit * 0.18);
    }

    float3 toFrag = input.WorldPos - CamPos.xyz;
    float dist = length(toFrag);
    float3 viewDir = toFrag / max(1.0, dist);
    float fogDist = saturate((dist - SunDir.w * 0.30) / max(150.0, SunDir.w * 0.72));
    float pitDepth = saturate((TileMeta.w - input.WorldPos.z) / 420.0);
    float pitHaze = diagnosticMode ? 0.0 : pitDepth * saturate(dist / 3600.0) * 0.12;
    float sunGlow = pow(saturate(dot(viewDir, sunDir)), 6.0);
    float3 sky = lerp(float3(0.73, 0.82, 0.91), float3(0.84, 0.88, 0.91), saturate(1.0 - abs(viewDir.z) * 2.4))
               + float3(0.09, 0.07, 0.03) * sunGlow;
    float fogFactor = saturate(fogDist * 0.84 + pitHaze);
    return float4(lerp(lit, sky, fogFactor), 1.0);
}
";

        internal const string CutAtlasHlsl = TexturesHlsl + @"
cbuffer CutAtlasCB : register(b0)
{
    float4x4 ViewProj;
    float4x4 LightViewProj;
    float4 CamPos;      // xyz = camPos, w = zMin
    float4 TileMeta;    // x = tilesX, y = tilesY, z = tileSize, w = zRef
    float4 SunDir;      // xyz = sun dir, w = fogDist
    float4 GeoDip;      // xy = dip slope, zw = pit centre
    float4 ViewMeta;    // x = viewMode, y = shadowStrength, z = aoShadowEnabled, w = zMax
    float4 TexMeta;     // y = CC0 materials on
};

Texture2DArray<float> HeightTiles : register(t0);
Texture2D<float> ShadowMap : register(t1);
Texture2D<float4> CutDetailTex : register(t3);
SamplerState CutSampler : register(s0);

struct VSIn {
    float3 Pos : POSITION;
    float3 Normal : NORMAL;
    float2 UV : TEXCOORD0;
};

struct PSIn {
    float4 Pos : SV_POSITION;
    float3 WorldPos : TEXCOORD0;
    float3 Normal : TEXCOORD1;
    float2 UV : TEXCOORD2;
};

static const float2 AoDirs[8] = {
    float2( 1.0,  0.0), float2(-1.0,  0.0),
    float2( 0.0,  1.0), float2( 0.0, -1.0),
    float2( 0.70710678,  0.70710678), float2(-0.70710678,  0.70710678),
    float2( 0.70710678, -0.70710678), float2(-0.70710678, -0.70710678)
};
static const float SelfShadowSteps[9] = { 10.0, 22.0, 40.0, 68.0, 108.0, 165.0, 240.0, 340.0, 470.0 };

PSIn VSMain(VSIn i)
{
    PSIn o;
    o.Pos = mul(float4(i.Pos, 1.0), ViewProj);
    o.WorldPos = i.Pos;
    o.Normal = i.Normal;
    o.UV = i.UV;
    return o;
}

float LoadHMetres(float2 wp)
{
    int ts = (int)TileMeta.z;
    int maxX = (int)TileMeta.x * ts - 1;
    int maxY = (int)TileMeta.y * ts - 1;
    int2 g = clamp((int2)floor(wp), int2(0, 0), int2(maxX, maxY));
    int tx = g.x / ts;
    int ty = g.y / ts;
    int lx = g.x - tx * ts;
    int row = ts - 1 - (g.y - ty * ts);
    uint raw = (uint)round(HeightTiles.Load(int4(lx, row, ty * (int)TileMeta.x + tx, 0)) * 65535.0);
    return CamPos.w + ((float)(raw >> 1) / 32767.0) * (ViewMeta.w - CamPos.w);
}

float3 StrataBaseColor(float3 wp)
{
    float faultT = saturate(((wp.x - GeoDip.z) * 0.7 - (wp.y - GeoDip.w) * 0.7 - 1200.0) / 300.0);
    float zRefLocal = TileMeta.w + GeoDip.x * (wp.x - GeoDip.z) + GeoDip.y * (wp.y - GeoDip.w) - 25.0 * faultT;
    float depth = zRefLocal - wp.z;
    float3 c;
    if (depth < 4.0)  c = float3(0.50, 0.40, 0.26);
    else if (depth < 15.0) c = float3(0.78, 0.66, 0.42);
    else if (depth < 30.0) c = float3(0.88, 0.82, 0.60);
    else if (depth < 48.0) c = float3(0.92, 0.88, 0.71);
    else if (depth < 62.0) c = float3(0.52, 0.55, 0.58);
    else if (depth < 85.0) c = float3(0.85, 0.78, 0.56);
    else if (depth < 100.0) c = float3(0.47, 0.35, 0.25);
    else if (depth < 125.0) c = float3(0.89, 0.83, 0.63);
    else if (depth < 150.0) c = float3(0.58, 0.58, 0.55);
    else if (depth < 180.0) c = float3(0.87, 0.79, 0.57);
    else if (depth < 200.0) c = float3(0.42, 0.31, 0.22);
    else if (depth < 235.0) c = float3(0.84, 0.77, 0.56);
    else if (depth < 260.0) c = float3(0.50, 0.46, 0.40);
    else if (depth < 300.0) c = float3(0.62, 0.50, 0.34);
    else if (depth < 330.0) c = float3(0.86, 0.78, 0.56);
    else if (depth < 347.0) c = float3(0.55, 0.56, 0.58);
    else if (depth < 372.0) c = float3(0.068, 0.062, 0.056);
    else if (depth < 376.0) c = float3(0.54, 0.50, 0.44);
    else if (depth < 417.0) c = float3(0.068, 0.062, 0.056);
    else c = float3(0.74, 0.68, 0.52);

    if (ViewMeta.x > 0.5 && ViewMeta.x < 1.5) {
        float ob = 347.0 - depth;
        float iso = abs(frac(ob / 25.0) - 0.5);
        float lineMask = smoothstep(0.03, 0.08, iso);
        if (depth >= 347.0 && depth < 372.0 || depth >= 376.0 && depth < 417.0)
            c = float3(0.08, 0.08, 0.10) + float3(0.25, 0.18, 0.02) * (1.0 - lineMask);
        else if (depth >= 372.0 && depth < 376.0)
            c = float3(0.25, 0.75, 0.85);
        else if (depth >= 417.0)
            c = float3(0.42, 0.36, 0.30);
        else {
            float t = saturate(ob / 347.0);
            float3 shallow = float3(0.95, 0.65, 0.12);
            float3 mid = float3(0.22, 0.62, 0.68);
            float3 deep = float3(0.18, 0.26, 0.48);
            c = t < 0.4 ? lerp(shallow, mid, t / 0.4) : lerp(mid, deep, (t - 0.4) / 0.6);
            c *= 0.65 + 0.35 * lineMask;
        }
        if (faultT > 0.05 && faultT < 0.95) c = lerp(c, float3(0.95, 0.25, 0.25), 0.75);
    } else {
        c = saturate(lerp(c, float3(0.84, 0.70, 0.48), 0.16) * 1.04);
    }

    if (ViewMeta.x >= 1.5 && ViewMeta.x < 2.5) {
        float cz = abs(frac(wp.z / 20.0) - 0.5);
        c *= 0.55 + 0.45 * smoothstep(0.025, 0.06, cz);
    }
    return c;
}

float SampleShadow(float3 wp, float4x4 lightVP, float strength)
{
    if (strength <= 0.01) return 1.0;
    float4 lp = mul(float4(wp, 1.0), lightVP);
    float2 uv = lp.xy * float2(0.5, -0.5) + 0.5;
    float z = lp.z / max(1e-5, lp.w);
    if (uv.x <= 0.01 || uv.x >= 0.99 || uv.y <= 0.01 || uv.y >= 0.99 || z <= 0.0 || z >= 1.0)
        return 1.0;
    int2 c = int2(uv * 2048.0);
    float bias = 0.0018;
    float lit = 0.0;
    [unroll]
    for (int dy = -1; dy <= 1; ++dy) {
        [unroll]
        for (int dx = -1; dx <= 1; ++dx) {
            float d = ShadowMap.Load(int3(clamp(c + int2(dx, dy), int2(0, 0), int2(2047, 2047)), 0));
            lit += (z - bias <= d) ? 1.0 : 0.0;
        }
    }
    return lerp(1.0 - strength, 1.0, lit / 9.0);
}

cbuffer CutPlaneCB : register(b1)
{
    float4 CutPlane;    // xy = normal towards the hidden side, z = offset, w = on
};

float4 PSMain(PSIn i) : SV_TARGET
{
    if (CutPlane.w > 0.5 && dot(i.WorldPos.xy, CutPlane.xy) > CutPlane.z) discard;
    float3 n = normalize(i.Normal);
    float3 sunDir = normalize(SunDir.xyz);
    // Sample packed [0,1]^2 UV-atlas detail texture (generated by g3.UVAtlasGenerator) without crossing chart boundaries
    float4 tex = CutDetailTex.Sample(CutSampler, saturate(i.UV));
    float3 texMod = tex.rgb * 1.13;
    float3 albedo = StrataBaseColor(i.WorldPos) * texMod;
    if (ViewMeta.x < 0.5 && TexMeta.y > 0.5) {
        float faultT = saturate(((i.WorldPos.x - GeoDip.z) * 0.7 - (i.WorldPos.y - GeoDip.w) * 0.7 - 1200.0) / 300.0);
        float depthT = TileMeta.w + GeoDip.x * (i.WorldPos.x - GeoDip.z) + GeoDip.y * (i.WorldPos.y - GeoDip.w) - 25.0 * faultT - i.WorldPos.z;
        int layerT = MatLayerForDepth(depthT);
        if (TexMeta.z > 0.5) {
            float3 matCol = MatTriplanar(layerT, i.WorldPos, n, 0.32) * 0.50 + MatTriplanar(layerT, i.WorldPos + float3(29.0, 17.0, 7.0), n, 0.055) * 0.50;
            albedo = lerp(albedo, matCol * texMod, 0.82);
        } else {
            float3 mT = MatDetail(layerT, i.WorldPos, n, length(i.WorldPos - CamPos.xyz));
            albedo *= lerp(float3(1.0, 1.0, 1.0), mT, 0.85);
        }
    }

    float ao = 1.0;
    float shTerrain = 1.0;
    if (ViewMeta.z > 0.5) {
        float occNear = 0.0;
        float occFar = 0.0;
        [unroll]
        for (int k = 0; k < 8; ++k) {
            float2 d = AoDirs[k];
            float dhN = LoadHMetres(i.WorldPos.xy + d * 6.5) - i.WorldPos.z;
            occNear += saturate(dhN * rsqrt(dhN * dhN + 42.25));
            float dhF = LoadHMetres(i.WorldPos.xy + d * 30.0) - i.WorldPos.z;
            occFar += saturate(dhF * rsqrt(dhF * dhF + 900.0));
        }
        ao = (1.0 - saturate((occNear * 0.125) * 0.58 + (occFar * 0.125) * 0.56) * 0.54) * (0.92 + 0.16 * tex.a);

        float horizLen = max(0.05, length(sunDir.xy));
        float2 sunXY = sunDir.xy / horizLen;
        float sunSlope = sunDir.z / horizLen;
        [unroll]
        for (int s = 0; s < 9; ++s) {
            float dist = SelfShadowSteps[s];
            float penumbra = max(2.4, dist * 0.085);
            shTerrain = min(shTerrain, smoothstep(-penumbra * 0.35, penumbra, (i.WorldPos.z + dist * sunSlope) - LoadHMetres(i.WorldPos.xy + sunXY * dist)));
        }
    }

    float ndl = saturate(dot(n, sunDir));
    float shMachine = SampleShadow(i.WorldPos, LightViewProj, ViewMeta.y);
    float sh = min(shMachine, lerp(1.0, shTerrain, 0.56));
    float hemi = 0.5 + 0.5 * n.z;
    float3 ambient = lerp(float3(0.45, 0.38, 0.30), float3(0.68, 0.80, 0.94), hemi) * 0.46 * ao;
    float3 backDir = normalize(float3(-sunDir.x, -sunDir.y, 0.45));
    float3 direct = float3(1.06, 1.01, 0.93) * (0.76 * ndl * sh + 0.09 * saturate(dot(n, backDir)) * ao);
    float3 lit = albedo * (ambient + direct);
    lit = lit * (1.0 + lit * 0.08) / (1.0 + lit * 0.18);

    float3 toFrag = i.WorldPos - CamPos.xyz;
    float dist = length(toFrag);
    float3 viewDir = toFrag / max(1.0, dist);
    float fogDist = saturate((dist - SunDir.w * 0.30) / max(150.0, SunDir.w * 0.72));
    float pitHaze = saturate((TileMeta.w - i.WorldPos.z) / 420.0) * saturate(dist / 3600.0) * 0.12;
    float sunGlow = pow(saturate(dot(viewDir, sunDir)), 6.0);
    float3 sky = lerp(float3(0.73, 0.82, 0.91), float3(0.84, 0.88, 0.91), saturate(1.0 - abs(viewDir.z) * 2.4))
               + float3(0.09, 0.07, 0.03) * sunGlow;
    return float4(lerp(lit, sky, saturate(fogDist * 0.84 + pitHaze)), 1.0);
}
";

        internal const string MeshHlsl = @"
cbuffer MeshCB : register(b0)
{
    float4x4 WorldViewProj;
    float4x4 World;
    float4x4 LightViewProj;
    float4 SunDir;
    float4 ShadowParams;
    float4 CamPos;
};

Texture2D<float> ShadowMap : register(t1);

struct VSIn {
    float3 Pos : POSITION;
    float3 Normal : NORMAL;
    float3 Color : COLOR;
};

struct PSIn {
    float4 Pos : SV_POSITION;
    float3 Normal : TEXCOORD0;
    float3 Color : TEXCOORD1;
    float3 WorldPos : TEXCOORD2;
};

PSIn VSMain(VSIn i)
{
    PSIn o;
    o.Pos = mul(float4(i.Pos, 1.0), WorldViewProj);
    o.Normal = mul(float4(i.Normal, 0.0), World).xyz;
    o.Color = i.Color;
    o.WorldPos = mul(float4(i.Pos, 1.0), World).xyz;
    return o;
}

float SampleMeshShadow(float3 wp, float4x4 lightVP, float strength)
{
    if (strength <= 0.01) return 1.0;
    float4 lp = mul(float4(wp, 1.0), lightVP);
    float2 uv = lp.xy * float2(0.5, -0.5) + 0.5;
    float z = lp.z / max(1e-5, lp.w);
    if (uv.x <= 0.01 || uv.x >= 0.99 || uv.y <= 0.01 || uv.y >= 0.99 || z <= 0.0 || z >= 1.0)
        return 1.0;
    int2 c = int2(uv * 2048.0);
    float bias = 0.0018;
    float lit = 0.0;
    [unroll]
    for (int dy = -1; dy <= 1; ++dy) {
        [unroll]
        for (int dx = -1; dx <= 1; ++dx) {
            float d = ShadowMap.Load(int3(clamp(c + int2(dx, dy), int2(0, 0), int2(2047, 2047)), 0));
            lit += (z - bias <= d) ? 1.0 : 0.0;
        }
    }
    return lerp(1.0 - strength, 1.0, lit / 9.0);
}

float4 PSMain(PSIn i) : SV_TARGET
{
    float3 n = normalize(i.Normal);
    float3 sunDir = normalize(SunDir.xyz);
    float ndl = saturate(dot(n, sunDir));
    float alpha = SunDir.w > 0.01 ? SunDir.w : 1.0;
    float3 col = i.Color;

    bool isBelt = (abs(col.r - 0.10) < 0.02 && abs(col.g - 0.11) < 0.02 && abs(col.b - 0.13) < 0.02);
    if (isBelt) {
        float w = sin((i.WorldPos.x * 0.45 + i.WorldPos.y * 0.45) - ShadowParams.y * 7.5);
        col *= (0.85 + 0.30 * step(0.35, w));
    }

    if (alpha <= 0.98) {
        float hemiT = 0.5 + 0.5 * n.z;
        float3 litT = col * (0.48 + 0.52 * ndl * (0.75 + 0.25 * hemiT));
        return float4(litT, alpha);
    }

    float sh = SampleMeshShadow(i.WorldPos, LightViewProj, ShadowParams.x);
    float3 toFrag = i.WorldPos - CamPos.xyz;
    float dist = length(toFrag);
    float3 viewDir = -toFrag / max(1.0, dist);
    float3 halfVec = normalize(sunDir + viewDir);
    float ndh = saturate(dot(n, halfVec));
    float fresnel = pow(1.0 - saturate(dot(n, viewDir)), 3.0);

    // Material-aware metallic / painted / glazed specular response
    float maxC = max(col.r, max(col.g, col.b));
    float minC = min(col.r, min(col.g, col.b));
    float sat = maxC - minC;
    bool isGlass = (col.b > col.r + 0.14 && col.g > col.r + 0.08);
    bool isSteel = (!isBelt && !isGlass && sat < 0.09 && maxC > 0.32);

    float specStr = isBelt ? 0.04 : (isGlass ? 0.62 : (isSteel ? 0.36 : 0.22));
    float shininess = isBelt ? 10.0 : (isGlass ? 64.0 : (isSteel ? 32.0 : 22.0));
    float3 specTint = isSteel ? lerp(float3(1.0, 1.0, 1.0), col, 0.55) : float3(1.0, 0.98, 0.94);
    float3 spec = specTint * (pow(ndh, shininess) * specStr * sh);

    float hemi = 0.5 + 0.5 * n.z;
    float3 skyAmb = float3(0.72, 0.82, 0.95);
    float3 groundAmb = float3(0.46, 0.40, 0.32);
    float3 ambient = lerp(groundAmb, skyAmb, hemi) * 0.48;
    float3 direct = float3(1.05, 1.00, 0.93) * (0.72 * ndl * sh);
    float3 lit = col * (ambient + direct) + spec;
    if (isGlass)
        lit += skyAmb * (0.24 * fresnel);

    if (ShadowParams.z > 100.0) {
        float fogDist = saturate((dist - ShadowParams.z * 0.30) / max(150.0, ShadowParams.z * 0.72));
        float3 rayDir = toFrag / max(1.0, dist);
        float sunGlow = pow(saturate(dot(rayDir, sunDir)), 6.0);
        float3 sky = lerp(float3(0.73, 0.82, 0.91), float3(0.84, 0.88, 0.91), saturate(1.0 - abs(rayDir.z) * 2.4))
                   + float3(0.09, 0.07, 0.03) * sunGlow;
        lit = lerp(lit, sky, fogDist * 0.82);
    }
    return float4(lit, 1.0);
}
";

        // ---- real machine data (Wikipedia): crawler speed 2-10 m/min, min. turning radius 50 m and more, slewing a few degrees per second ----
        public const float DriveSpeed = 0.12f;          // m/s (about 7 m/min)
        public const float InPlaceTurnRate = 0.02f;     // rad/s turning the undercarriage on the spot
        public const float SlewRate = 0.035f;           // rad/s superstructure swing (about 2 deg/s)
        public float MinTurnRadius = 60f;
        public float TimeScale = 40f;
        /// <summary> Opacity of planned excavation/dumping volume overlays (0..0.4; default 0.10 keeps terrain clearly visible). </summary>
        public float VolumeOverlayAlpha = 0.10f;
        public double SimSeconds;
        public int ViewMode;
        public event Action<float> OnFrameTick;

        IntPtr _hwnd;
        ID3D11Device _device;
        ID3D11DeviceContext _ctx;
        IDXGISwapChain1 _swapChain;
        ID3D11RenderTargetView _rtv;
        ID3D11DepthStencilView _dsv;
        ID3D11Texture2D _depthTex;

        ID3D11VertexShader _terrainVS, _meshVS, _shadowVS, _cutAtlasVS;
        ID3D11PixelShader _terrainPS, _meshPS, _cutAtlasPS;
        ID3D11InputLayout _terrainLayout, _meshLayout, _cutAtlasLayout;
        ID3D11Buffer _terrainCB, _meshCB, _shadowCB, _cutAtlasCB;
        ID3D11RasterizerState _rsTerrain, _rsMesh, _rsNoCull, _rsShadow, _rsCutAtlas, _rsWire;
        ID3D11Texture2D _cutTex;
        ID3D11ShaderResourceView _cutTexSRV;
        ID3D11SamplerState _cutSampler;
        // surface textures: aerial photo (one slice per 1 km tile), CC0 material colour maps, optional OSM clip mask, and their sampler
        ID3D11Texture2D _orthoTex, _matTex, _clipMaskTex;
        ID3D11ShaderResourceView _orthoSRV, _matSRV, _clipMaskSRV;
        ID3D11SamplerState _texSampler;
        Vector4 _orthoMeta;
        /// <summary> switch for the aerial photo and the CC0 material grain (the procedural colours are used when off or not loaded) </summary>
        public bool OrthoPhotoEnabled = true;
        public bool MaterialsEnabled = true;
        public bool TexturesEnabled {
            get => OrthoPhotoEnabled || MaterialsEnabled;
            set { OrthoPhotoEnabled = value; MaterialsEnabled = value; }
        }
        public bool AerialDerivedMaterials;
        public bool ClipToOsmBoundary;
        public bool OrthophotoLoaded => _orthoSRV != null;
        public bool MaterialsLoaded => _matSRV != null;
        const int MatTexSize = 1024;
        ID3D11Texture2D _shadowTex;
        ID3D11DepthStencilView _shadowDsv;
        ID3D11ShaderResourceView _shadowSrv;
        ID3D11BlendState _blendAlpha;
        ID3D11DepthStencilState _dssNoWrite, _dssNoDepth;
        ID3D11Buffer _ssVB, _ssIB, _secVB, _secIB, _wtVB, _wtIB, _ddVB, _ddIB, _slipVB, _slipIB, _lakeVB, _lakeIB, _lakeDumpVB, _lakeDumpIB, _subVB, _subIB, _certVB, _certIB, _designVB, _designIB, _pushVB, _pushIB, _radarVB, _radarIB, _scanVB, _scanWireVB, _scanIB;
        int _ssIdx, _secIdx, _wtIdx, _ddIdx, _slipIdx, _lakeIdx, _lakeDumpIdx, _subIdx, _certIdx, _designIdx, _pushIdx, _radarIdx, _scanIdx;

        sealed class GpuCutAtlasBatch
        {
            public ID3D11Buffer VB, IB;
            public int IndexCount;
            public void Dispose() { VB?.Dispose(); IB?.Dispose(); VB = null; IB = null; IndexCount = 0; }
        }
        readonly List<GpuCutAtlasBatch> _cutAtlasBatches = new List<GpuCutAtlasBatch>();
        Vector3 _frameCamPos;
        float _frameFogDist;

        /// <summary> Enables multi-scale heightfield ambient occlusion and soft terrain self-shadowing. </summary>
        public bool EnableTerrainShadowsAndAo = true;
        /// <summary> Enables UV-atlas textured 3D exact-cut face rendering (via g3.UVAtlasGenerator). </summary>
        public bool ShowExactCutAtlas = true;
        public int AtlasChunkCount { get; private set; }
        public int AtlasChartCount { get; private set; }
        public int AtlasTriangleCount { get; private set; }
        public int AtlasBatchCount { get; private set; }
        /// <summary> vertical section through the deposit (drawn over the terrain) </summary>
        public bool ShowSection;
        /// <summary> X-ray view: the subsurface horizons are drawn translucent over the terrain (no depth test against it) </summary>
        public bool ShowSubsurface;
        /// <summary> 3D Darcy steady-state groundwater table surface </summary>
        public bool ShowWaterTable;
        /// <summary> 3D Darcy drawdown map draped over the terrain surface </summary>
        public bool ShowDrawdownMap;
        /// <summary> 3D critical slip surface (translucent over the pit slope) </summary>
        public bool ShowSlipSurface;
        /// <summary> 3D certified terrain slope / bench shell (TerrainSlopeDesign) </summary>
        public bool ShowCertifiedSlope;
        /// <summary> 3D post-mining pit lake water surface </summary>
        public bool ShowPitLake;
        /// <summary> 3D engineered shore backfill (Verkippung / dump wedge) for the pit lake </summary>
        public bool ShowPitLakeBackfill;
        /// <summary> 3D consolidation subsidence heatmap drape </summary>
        public bool ShowSubsidenceMap;
        /// <summary> 3D rule-based DesignSurface target shell (non-certified, synthetic geology) </summary>
        public bool ShowDesignSurface;
        /// <summary> 3D PushbackScheduler nested phase drape (non-certified, synthetic geology) </summary>
        public bool ShowPushbackPhases;
        /// <summary> 3D SurfaceChangeRadar E0->E2 actual-vs-planned drape (non-certified) </summary>
        public bool ShowRadarOverlay;
        /// <summary> 3D reconstructed LiDAR / scan-to-surface mesh overlay </summary>
        public bool ShowScanSurface;
        /// <summary> Draw triangle wireframe over the 3D scan surface overlay </summary>
        public bool ShowScanWireframe = true;

        ID3D11Buffer _centerVB, _centerIB, _ringVB, _ringIB;
        /// <summary>Half width of the 1 m terrain mesh around the focus in metres: 64, 128 or 256. Applied at the next frame.</summary>
        public int FineRadius = ClipmapLayout.DefaultFineRadius;
        int _builtFineRadius;
        int _centerIndices, _ringIndices;

        ID3D11Texture2D _heightArray;
        ID3D11ShaderResourceView _heightSRV;
        ID3D11Texture2D _deltaArray;
        ID3D11ShaderResourceView _deltaSRV;
        readonly short[] _deltaBuf = new short[DgmTileStore.TileSize * DgmTileStore.TileSize];

        ID3D11Buffer _underVB, _underIB, _superVB, _superIB, _boomVB, _boomIB, _wheelVB, _wheelIB, _ovVB, _ovIB, _volVB, _volIB, _pendingSweepVB, _pendingSweepIB;
        int _pendingSweepIdx;
        ID3D11Buffer _markVB, _markIB;
        int _markIdx;
        Vector3? _markAt;
        (int count, long firstSeq, long lastSeq) _pendingSweepSig;
        int _underIdx, _superIdx, _boomIdx, _wheelIdx, _ovIdx, _volIdx;
        bool _useExternalExcavator;
        MachineSplitTier _extSplitTier = MachineSplitTier.RigidFallback;
        Vector3 _extBoomPivot = new Vector3(4f, 0f, 30f);
        Vector3 _extWheelPivot = new Vector3(81f, 0f, 11.8f);
        ID3D11Buffer _extUnderVB, _extUnderIB, _extSuperVB, _extSuperIB, _extBoomVB, _extBoomIB, _extWheelVB, _extWheelIB;
        int _extUnderIdx, _extSuperIdx, _extBoomIdx, _extWheelIdx;
        ID3D11Buffer _spUnderVB, _spUnderIB, _spSuperVB, _spSuperIB, _spBoomVB, _spBoomIB, _bswVB, _bswIB, _hopperVB, _hopperIB, _bridgeVB, _bridgeIB, _cableVB, _cableIB;
        int _spUnderIdx, _spSuperIdx, _spBoomIdx, _bswIdx, _hopperIdx, _bridgeIdx, _cableIdx;
        ID3D11Buffer _bvVB, _bvIB, _convVB, _convIB, _partVB, _partIB, _dustVB, _dustIB;
        int _bvIdx, _convIdx, _partIdx, _dustIdx;
        Vector3? _bvPos;
        bool _hasActiveFlow;
        float _beltAnimTime;
        public bool ShowHeroExcavator = true;
        List<ExcavatorPose> _autoExcPoses = new List<ExcavatorPose>();
        List<SpreaderPose> _spreaderPoses = new List<SpreaderPose>();
        List<HopperPose> _hopperPoses = new List<HopperPose>();
        List<BridgePose> _bridgePoses = new List<BridgePose>();
        ExcavatorSpec _builtSpec = ExcavatorSpec.Bagger288;
        SpreaderModelSpec _spreaderSpec = SpreaderModelSpec.Default;

        int _width = 800, _height = 600;
        DgmTileStore _store;

        // camera (metres, Z-up)
        public Vector3 Target = new Vector3(5000, 5000, 50);
        public float OrbitDist = 4500f;
        public float Yaw = 0.85f, Pitch = -0.62f;
        public bool FollowExcavator;
        public ViewportCameraMode CameraMode { get; set; } = ViewportCameraMode.Orbit;
        public bool EgoControlActive { get; set; }
        public int ControlledExcavatorIndex { get; set; } = -1;
        public float CabLookYaw { get; set; }
        public float CabLookPitch { get; set; }
        public const float CabLookMaxYawRad = 135f * MathF.PI / 180f;
        public const float CabLookMinPitchRad = -0.95f;
        public const float CabLookMaxPitchRad = 0.75f;
        public float ChaseYawOffset { get; set; }
        public float ChasePitchRad { get; set; } = 0.36f;
        public float ChaseDistM { get; set; } = 165f;
        public const float ChaseMinPitchRad = 0.04f;
        public const float ChaseMaxPitchRad = 1.38f;
        public const float ChaseMinDistM = 45f;
        public const float ChaseMaxDistM = 650f;
        public event Action OnEgoWheelToggle;
        public event Action OnEgoCameraCycle;
        public event Action OnEgoReleaseRequested;

        // Visual-only pose smoothing for the controlled excavator in Ego Mode, or direct 60 Hz pose from EgoKinematicsEngine
        bool _egoVisInit;
        bool _egoDirectPoseDriven;
        DgmTileStore.TerrainHeightSnapshot _liveEgoHeightSnap;
        double _egoVisX, _egoVisY, _egoVisZ;
        float _egoVisYaw, _egoVisPitch, _egoVisRoll, _egoVisSlew, _egoVisBoomPitch, _egoVisWheelSpin;

        public void FocusViewport() { if (_hwnd != IntPtr.Zero) SetFocus(_hwnd); }
        public void ResetEgoPoseSmoothing() { _egoVisInit = false; _egoDirectPoseDriven = false; }

        /// <summary>
        /// Updates the controlled excavator render pose directly from the decoupled 60 Hz
        /// <see cref="EgoKinematicsEngine"/> reading an immutable <see cref="DgmTileStore.TerrainHeightSnapshot"/>.
        /// Never waits on the simulation worker.
        /// </summary>
        public void SetLiveEgoPose(EgoPoseHandoff pose, DgmTileStore.TerrainHeightSnapshot heightSnap)
        {
            _liveEgoHeightSnap = heightSnap;
            if (pose == null) { _egoDirectPoseDriven = false; return; }
            _egoDirectPoseDriven = true;
            _egoVisX = pose.Pos.X;
            _egoVisY = pose.Pos.Y;
            _egoVisZ = pose.Z;
            _egoVisYaw = pose.Yaw;
            _egoVisPitch = pose.GroundPitch;
            _egoVisRoll = pose.GroundRoll;
            _egoVisSlew = pose.BoomSlew;
            _egoVisBoomPitch = pose.BoomPitch;
            _egoVisWheelSpin = pose.WheelSpin;
            _egoVisInit = true;
        }

        /// <summary>
        /// Updates the translucent pending-sweep overlay showing bucket-wheel sweeps recorded by
        /// <see cref="EgoKinematicsEngine"/> that are awaiting asynchronous ExactBoolean commit.
        /// Closes display latency without dropping or throttling cuts.
        /// </summary>
        public void SetRefusalMarker(Vector3? at)
        {
            if (_device == null) return;
            if (at.HasValue == _markAt.HasValue && (!at.HasValue || Vector3.DistanceSquared(at.Value, _markAt.Value) < 1f)) return;
            _markAt = at;
            _markVB?.Dispose(); _markIB?.Dispose(); _markVB = null; _markIB = null; _markIdx = 0;
            if (!at.HasValue) return;
            var v = new List<VertexPNColor>(); var idx = new List<uint>();
            var red = new Vector3(1.0f, 0.18f, 0.10f);
            AddRod(v, idx, at.Value, at.Value + new Vector3(0f, 0f, 34f), 1.2f, red);
            AddBox(v, idx, at.Value + new Vector3(0f, 0f, 38f), new Vector3(7f, 7f, 7f), red);
            _markIdx = idx.Count;
            _markVB = _device.CreateBuffer(v.ToArray().AsSpan(), BindFlags.VertexBuffer);
            _markIB = _device.CreateBuffer(idx.ToArray().AsSpan(), BindFlags.IndexBuffer);
        }

        public void SetPendingEgoSweeps(IReadOnlyList<WheelSweepSegment> sweeps)
        {
            if (_device == null) return;
            var sig = (sweeps == null || sweeps.Count == 0)
                ? (0, 0L, 0L)
                : (sweeps.Count, sweeps[0].Seq, sweeps[sweeps.Count - 1].Seq);
            if (sig == _pendingSweepSig) return;
            _pendingSweepSig = sig;
            _pendingSweepVB?.Dispose(); _pendingSweepIB?.Dispose();
            _pendingSweepVB = null; _pendingSweepIB = null; _pendingSweepIdx = 0;
            if (sig.Item1 == 0) return;

            var pos = new List<Vector3>();
            var norm = new List<Vector3>();
            var idx = new List<uint>();
            ExcavatorWheelKinematics.BuildPendingSweepOverlay(_builtSpec, sweeps, pos, norm, idx);
            if (idx.Count == 0) return;

            var col = new Vector3(0.18f, 0.85f, 0.96f);
            var verts = new VertexPNColor[pos.Count];
            for (int i = 0; i < pos.Count; ++i)
                verts[i] = new VertexPNColor { Pos = pos[i], Normal = norm[i], Color = col };
            _pendingSweepIdx = idx.Count;
            _pendingSweepVB = _device.CreateBuffer(verts.AsSpan(), BindFlags.VertexBuffer);
            _pendingSweepIB = _device.CreateBuffer(idx.ToArray().AsSpan(), BindFlags.IndexBuffer);
        }

        // excavator pose (metres)
        public double ExcX = 5000, ExcY = 5000, ExcZ = 50;
        public float ExcYaw, ExcSlew, ExcBoomPitch, ExcWheelSpin, ExcPitch, ExcRoll;

        // drive state
        TaskCompletionSource<bool> _driveTcs;
        List<Vector2> _route;
        int _ri;
        float? _endHeading;
        bool _keepSlew;
        float _driveScale;
        bool _chase;

        // swing state
        TaskCompletionSource<bool> _swingTcs;
        readonly Queue<SwingSeg> _swings = new Queue<SwingSeg>();
        SwingSeg _cur;
        float _segT;

        // input state
        bool _dragging, _draggingItem;
        int _dragBtn, _lastX, _lastY;
        bool _moved;
        readonly HashSet<System.Windows.Input.Key> _keys = new HashSet<System.Windows.Input.Key>();
        readonly Stopwatch _clock = Stopwatch.StartNew();
        readonly FrameTimeTracker _frameTimes = new FrameTimeTracker(240);
        double _lastTime, _fpsTimer;
        bool _hasLastTime;
        int _fpsFrames;
        public int CurrentFps { get; private set; }
        public int ViewportWidth => _width;
        public int ViewportHeight => _height;
        public FrameTimeSnapshot GetFrameTimeSnapshot() => _frameTimes.Snapshot();
        public void ResetFrameTimeStats()
        {
            _frameTimes.Reset();
            _perfRingPos = 0;
            _perfRingCount = 0;
            _frameSpikes.Clear();
            _totalFrameSpikes = 0;
            _fpsFrames = 0;
            _fpsTimer = 0.0;
            _hasLastTime = false;
        }
        public string ActiveEgoKeysText { get; private set; } = "none";
        /// <summary> The window or view does not have the keyboard and no driving key arrives. </summary>
        public bool EgoKeysNotReaching { get; private set; }

        const int PerfRingCap = 120;
        readonly double[] _ringGapMs = new double[PerfRingCap];
        readonly double[] _ringCpuMs = new double[PerfRingCap];
        readonly double[] _ringTickMs = new double[PerfRingCap];
        readonly double[] _ringDrawMs = new double[PerfRingCap];
        readonly double[] _ringPresentMs = new double[PerfRingCap];
        readonly double[] _ringAtlasMs = new double[PerfRingCap];
        int _perfRingPos, _perfRingCount;
        double _lastFrameAtlasMs, _lastFrameDrawMs, _lastFramePresentMs;
        readonly Queue<string> _frameSpikes = new Queue<string>(64);
        int _totalFrameSpikes;

        public FramePerfSummary GetFramePerfSummary()
        {
            int n = _perfRingCount;
            if (n <= 0) return new FramePerfSummary(CurrentFps, _width, _height, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, _totalFrameSpikes);
            static (double p50, double p95, double max) Pct(double[] src, int count)
            {
                var tmp = new double[count];
                Array.Copy(src, tmp, count);
                Array.Sort(tmp);
                double p50 = tmp[Math.Clamp((int)Math.Ceiling(0.50 * count) - 1, 0, count - 1)];
                double p95 = tmp[Math.Clamp((int)Math.Ceiling(0.95 * count) - 1, 0, count - 1)];
                return (p50, p95, tmp[count - 1]);
            }
            var g = Pct(_ringGapMs, n);
            var c = Pct(_ringCpuMs, n);
            var t = Pct(_ringTickMs, n);
            var d = Pct(_ringDrawMs, n);
            var p = Pct(_ringPresentMs, n);
            var a = Pct(_ringAtlasMs, n);
            return new FramePerfSummary(CurrentFps, _width, _height, g.p50, g.p95, g.max, c.p50, c.p95, c.max, t.p50, t.p95, t.max, d.p50, d.p95, d.max, p.p50, p.p95, p.max, a.max, _totalFrameSpikes);
        }

        public string[] GetRecentFrameSpikes() => _frameSpikes.ToArray();

        public event Action<Vector3> OnTerrainClicked;
        public Func<Vector3, bool> OnTerrainLeftDown;
        public event Action<Vector3> OnTerrainDrag;
        public event Action OnTerrainDragEnd;
        public event Action<Vector3> OnCursorMoved;
        public event Action<int> OnFpsUpdated;

        public bool IsBusy => _driveTcs != null || _swingTcs != null;

        protected override HandleRef BuildWindowCore(HandleRef hwndParent)
        {
            const int WS_CHILD = 0x40000000, WS_VISIBLE = 0x10000000, SS_NOTIFY = 0x0100;
            _hwnd = CreateWindowEx(0, "static", "", WS_CHILD | WS_VISIBLE | SS_NOTIFY, 0, 0, _width, _height, hwndParent.Handle, IntPtr.Zero, IntPtr.Zero, IntPtr.Zero);
            InitD3D11();
            CompositionTarget.Rendering += OnRenderFrame;
            return new HandleRef(this, _hwnd);
        }

        protected override void DestroyWindowCore(HandleRef hwnd)
        {
            CompositionTarget.Rendering -= OnRenderFrame;
            DisposeD3D11();
            DestroyWindow(hwnd.Handle);
        }

        protected override void OnWindowPositionChanged(System.Windows.Rect rcBoundingBox)
        {
            base.OnWindowPositionChanged(rcBoundingBox);
            int w = Math.Max(16, (int)rcBoundingBox.Width);
            int h = Math.Max(16, (int)rcBoundingBox.Height);
            if (w != _width || h != _height) ResizeSwapChain(w, h);
        }

        protected override IntPtr WndProc(IntPtr hwnd, int msg, IntPtr wParam, IntPtr lParam, ref bool handled)
        {
            const int WM_LBUTTONDOWN = 0x0201, WM_LBUTTONUP = 0x0202, WM_RBUTTONDOWN = 0x0204, WM_RBUTTONUP = 0x0205;
            const int WM_MBUTTONDOWN = 0x0207, WM_MBUTTONUP = 0x0208, WM_MOUSEMOVE = 0x0200, WM_MOUSEWHEEL = 0x020A;
            int x = (short)(lParam.ToInt64() & 0xFFFF);
            int y = (short)((lParam.ToInt64() >> 16) & 0xFFFF);

            switch (msg) {
                case WM_LBUTTONDOWN:
                    SetFocus(_hwnd);
                    if (!EgoControlActive && _store != null && OnTerrainLeftDown != null && TryPick(x, y, out Vector3 hitDown) && OnTerrainLeftDown(hitDown)) {
                        _draggingItem = true;
                        _dragging = false;
                        SetCapture(_hwnd);
                        handled = true;
                        break;
                    }
                    _dragging = true;
                    _dragBtn = 0;
                    _lastX = x; _lastY = y; _moved = false;
                    SetCapture(_hwnd);
                    handled = true;
                    break;
                case WM_RBUTTONDOWN:
                case WM_MBUTTONDOWN:
                    SetFocus(_hwnd);
                    _dragging = true;
                    _dragBtn = msg == WM_RBUTTONDOWN ? 2 : 1;
                    _lastX = x; _lastY = y; _moved = false;
                    SetCapture(_hwnd);
                    handled = true;
                    break;
                case WM_LBUTTONUP:
                case WM_RBUTTONUP:
                case WM_MBUTTONUP:
                    if (_draggingItem) {
                        _draggingItem = false;
                        ReleaseCapture();
                        OnTerrainDragEnd?.Invoke();
                    } else if (_dragging) {
                        bool wasClick = !_moved && _dragBtn == 0;
                        _dragging = false;
                        ReleaseCapture();
                        if (!EgoControlActive && wasClick && TryPick(x, y, out Vector3 hit)) OnTerrainClicked?.Invoke(hit);
                    }
                    handled = true;
                    break;
                case WM_MOUSEMOVE:
                    if (_draggingItem) {
                        if (_store != null && TryPick(x, y, out Vector3 dragHit)) OnTerrainDrag?.Invoke(dragHit);
                        handled = true;
                        break;
                    }
                    if (_dragging) {
                        int dx = x - _lastX, dy = y - _lastY;
                        if (Math.Abs(dx) + Math.Abs(dy) > 3) _moved = true;
                        if (_moved) {
                            if (CameraMode == ViewportCameraMode.Cab) {
                                CabLookYaw = Math.Clamp(CabLookYaw - dx * 0.005f, -CabLookMaxYawRad, CabLookMaxYawRad);
                                CabLookPitch = Math.Clamp(CabLookPitch - dy * 0.005f, CabLookMinPitchRad, CabLookMaxPitchRad);
                            } else if (CameraMode == ViewportCameraMode.Chase) {
                                ChaseYawOffset = MathF.IEEERemainder(ChaseYawOffset - dx * 0.006f, 2f * MathF.PI);
                                ChasePitchRad = Math.Clamp(ChasePitchRad + dy * 0.006f, ChaseMinPitchRad, ChaseMaxPitchRad);
                            } else if (_dragBtn == 2 || _dragBtn == 1) {
                                Vector3 f = LookDir();
                                Vector3 flat = Vector3.Normalize(new Vector3(f.X, f.Y, 0));
                                Vector3 right = new Vector3(flat.Y, -flat.X, 0);
                                float scale = OrbitDist * 0.0018f;
                                Target -= right * (dx * scale);
                                Target += flat * (dy * scale);
                            } else {
                                Yaw -= dx * 0.006f;
                                Pitch = Math.Clamp(Pitch - dy * 0.006f, -1.52f, 0.35f);
                            }
                            _lastX = x; _lastY = y;
                        }
                    } else if (_store != null && TryPick(x, y, out Vector3 hp)) {
                        OnCursorMoved?.Invoke(hp);
                    }
                    handled = true;
                    break;
                case WM_MOUSEWHEEL:
                    int delta = (short)((wParam.ToInt64() >> 16) & 0xFFFF);
                    if (CameraMode == ViewportCameraMode.Chase)
                        ChaseDistM = Math.Clamp(ChaseDistM * MathF.Exp(-delta * 0.001f), ChaseMinDistM, ChaseMaxDistM);
                    else
                        OrbitDist = Math.Clamp(OrbitDist * MathF.Exp(-delta * 0.001f), 8f, 25000f);
                    handled = true;
                    break;
                case 0x0087: // WM_GETDLGCODE — prevent WPF/Win32 dialog navigation from stealing arrow keys from the viewport
                    handled = true;
                    return (IntPtr)0x0007; // DLGC_WANTARROWS | DLGC_WANTTAB | DLGC_WANTALLKEYS
                case 0x0100: // WM_KEYDOWN
                case 0x0104:
                    SetKey(System.Windows.Input.KeyInterop.KeyFromVirtualKey((int)wParam.ToInt64()), true);
                    handled = true;
                    break;
                case 0x0101: // WM_KEYUP
                case 0x0105:
                    SetKey(System.Windows.Input.KeyInterop.KeyFromVirtualKey((int)wParam.ToInt64()), false);
                    handled = true;
                    break;
                case 0x0008: // WM_KILLFOCUS
                    _keys.Clear();
                    break;
            }
            return base.WndProc(hwnd, msg, wParam, lParam, ref handled);
        }

        public void SetKey(System.Windows.Input.Key k, bool down)
        {
            bool wasDown = _keys.Contains(k);
            if (down) _keys.Add(k); else _keys.Remove(k);
            if (down && !wasDown) {
                if (EgoControlActive) {
                    if (k == System.Windows.Input.Key.Space) { OnEgoWheelToggle?.Invoke(); return; }
                    if (k == System.Windows.Input.Key.C) { OnEgoCameraCycle?.Invoke(); return; }
                    if (k == System.Windows.Input.Key.Escape) { OnEgoReleaseRequested?.Invoke(); return; }
                }
                if (k == System.Windows.Input.Key.F) FocusExcavator();
            }
        }

        public void ClearKeys() => _keys.Clear();

        bool IsHostWindowForeground()
        {
            if (_hwnd == IntPtr.Zero) return false;
            IntPtr fg = GetForegroundWindow();
            if (fg == IntPtr.Zero) return false;
            const uint GA_ROOT = 2;
            IntPtr root = GetAncestor(_hwnd, GA_ROOT);
            return fg == root || fg == _hwnd;
        }

        bool IsKeyDownLive(System.Windows.Input.Key key, int vk, bool pollForeground)
            => _keys.Contains(key) || (pollForeground && (GetAsyncKeyState(vk) & 0x8000) != 0);

        protected override bool TranslateAcceleratorCore(ref System.Windows.Interop.MSG msg, System.Windows.Input.ModifierKeys modifiers)
        {
            if (EgoControlActive && (msg.message == 0x0100 || msg.message == 0x0104 || msg.message == 0x0101 || msg.message == 0x0105)) {
                var k = System.Windows.Input.KeyInterop.KeyFromVirtualKey((int)msg.wParam.ToInt64());
                if (k is System.Windows.Input.Key.W or System.Windows.Input.Key.S or System.Windows.Input.Key.A or System.Windows.Input.Key.D
                    or System.Windows.Input.Key.Left or System.Windows.Input.Key.Right or System.Windows.Input.Key.Up or System.Windows.Input.Key.Down
                    or System.Windows.Input.Key.Space or System.Windows.Input.Key.C or System.Windows.Input.Key.Escape
                    or System.Windows.Input.Key.LeftShift or System.Windows.Input.Key.RightShift) {
                    bool down = msg.message == 0x0100 || msg.message == 0x0104;
                    bool isRepeat = down && ((msg.lParam.ToInt64() & 0x40000000L) != 0);
                    if (!isRepeat) SetKey(k, down);
                    return true;
                }
            }
            return base.TranslateAcceleratorCore(ref msg, modifiers);
        }

        /// <summary>
        /// Reads the currently held keyboard state into a normalized <see cref="ManualControlInput"/> struct
        /// for the background simulation worker (W/S drive, A/D steer, Left/Right slew, Up/Down boom pitch, Shift precise).
        /// Polls foreground Win32 key state via <see cref="GetAsyncKeyState"/> in addition to the message set so
        /// WPF/HwndHost focus transitions never drop held driving keys.
        /// </summary>
        public ManualControlInput BuildManualControlInput(bool wheelOn, float funSpeedMult, bool ignoreBreakdowns, bool reallyFunMode = false)
        {
            bool poll = IsHostWindowForeground()
                && !(System.Windows.Input.Keyboard.FocusedElement is System.Windows.Controls.Primitives.TextBoxBase);
            float drive = 0f;
            if (IsKeyDownLive(System.Windows.Input.Key.W, 0x57, poll)) drive += 1f;
            if (IsKeyDownLive(System.Windows.Input.Key.S, 0x53, poll)) drive -= 1f;
            float steer = 0f;
            if (IsKeyDownLive(System.Windows.Input.Key.A, 0x41, poll)) steer += 1f;
            if (IsKeyDownLive(System.Windows.Input.Key.D, 0x44, poll)) steer -= 1f;
            float slew = 0f;
            if (IsKeyDownLive(System.Windows.Input.Key.Left, 0x25, poll)) slew += 1f;
            if (IsKeyDownLive(System.Windows.Input.Key.Right, 0x27, poll)) slew -= 1f;
            float pitch = 0f;
            if (IsKeyDownLive(System.Windows.Input.Key.Up, 0x26, poll)) pitch -= 1f;   // lift boom up (negative BoomPitch)
            if (IsKeyDownLive(System.Windows.Input.Key.Down, 0x28, poll)) pitch += 1f; // dip boom down (positive BoomPitch)
            bool precise = IsKeyDownLive(System.Windows.Input.Key.LeftShift, 0xA0, poll)
                || IsKeyDownLive(System.Windows.Input.Key.RightShift, 0xA1, poll);
            var held = new List<string>(6);
            if (drive > 0f) held.Add("W"); else if (drive < 0f) held.Add("S");
            if (steer > 0f) held.Add("A"); else if (steer < 0f) held.Add("D");
            if (slew > 0f) held.Add("Left"); else if (slew < 0f) held.Add("Right");
            if (pitch < 0f) held.Add("Up"); else if (pitch > 0f) held.Add("Down");
            if (precise) held.Add("Shift");
            if (wheelOn) held.Add("Wheel");
            EgoKeysNotReaching = !poll && drive == 0f && steer == 0f && slew == 0f && pitch == 0f;
            ActiveEgoKeysText = held.Count > 0 ? string.Join("+", held) : (poll ? "none" : "unfocused");
            return new ManualControlInput {
                DriveThrottle = drive,
                Steer = steer,
                SlewInput = slew,
                PitchInput = pitch,
                WheelOn = wheelOn,
                PreciseMode = precise,
                FunSpeedMultiplier = funSpeedMult,
                IgnoreBreakdowns = ignoreBreakdowns,
                ReallyFunMode = reallyFunMode
            };
        }

        public void FocusExcavator()
        {
            Target = new Vector3((float)ExcX, (float)ExcY, (float)ExcZ + 15f);
            OrbitDist = 380f;
            Pitch = -0.55f;
        }

        public void SetPreset(string name)
        {
            if (_store == null) return;
            float cx = (float)(_store.WidthMetres * 0.5), cy = (float)(_store.HeightMetres * 0.5);
            float cz = _store.SampleHeight(cx, cy);
            if (name == "overview") { Target = new Vector3(cx, cy, cz); OrbitDist = (float)(_store.WidthMetres * 0.95); Yaw = 0.85f; Pitch = -0.62f; }
            else if (name == "top") { Target = new Vector3(cx, cy, cz); OrbitDist = (float)(_store.WidthMetres * 1.05); Yaw = MathF.PI / 2; Pitch = -1.48f; }
            else if (name == "pit") { Target = new Vector3(cx, cy, cz); OrbitDist = 1800f; Yaw = 0.7f; Pitch = -0.5f; }
            else if (name == "excavator") FocusExcavator();
        }

        /// <summary> always a Texture2DArray view, also for one slice (the shader declares an array) </summary>
        static ShaderResourceViewDescription ArrayViewDesc(int slices, int mips) => new ShaderResourceViewDescription {
            Format = Format.R8G8B8A8_UNorm,
            ViewDimension = ShaderResourceViewDimension.Texture2DArray,
            Texture2DArray = new Texture2DArrayShaderResourceView { MostDetailedMip = 0, MipLevels = (uint)mips, FirstArraySlice = 0, ArraySize = (uint)slices }
        };

        static int MipCount(int size) { int n = 1; while (size > 1) { size >>= 1; ++n; } return n; }

        void EnsureTexSampler()
        {
            if (_texSampler != null) return;
            var sd = new SamplerDescription(Filter.Anisotropic, TextureAddressMode.Wrap, TextureAddressMode.Wrap, TextureAddressMode.Wrap) { MaxAnisotropy = 8 };
            sd.MaxLOD = float.MaxValue;
            _texSampler = _device.CreateSamplerState(sd);
        }

        /// <summary> drops the aerial photo (a new terrain block has another one) </summary>
        public void ClearOrthophoto()
        {
            _orthoSRV?.Dispose(); _orthoSRV = null;
            _orthoTex?.Dispose(); _orthoTex = null;
        }

        /// <summary> uploads the aerial photo tiles (one array slice each, with mip levels) </summary>
        public void SetOrthophoto(OrthoMosaic m)
        {
            ClearOrthophoto();
            if (_device == null || m == null || m.Tiles == null || m.Tiles.Length == 0 || m.ValidTiles == 0) return;
            EnsureTexSampler();
            int mips = MipCount(m.TexSize);
            var desc = new Texture2DDescription {
                Width = (uint)m.TexSize, Height = (uint)m.TexSize, MipLevels = (uint)mips, ArraySize = (uint)m.Tiles.Length,
                Format = Format.R8G8B8A8_UNorm, SampleDescription = new SampleDescription(1, 0),
                BindFlags = BindFlags.ShaderResource | BindFlags.RenderTarget, Usage = ResourceUsage.Default,
                MiscFlags = ResourceOptionFlags.GenerateMips
            };
            _orthoTex = _device.CreateTexture2D(desc);
            for (int i = 0; i < m.Tiles.Length; ++i)
                _ctx.UpdateSubresource(m.Tiles[i].AsSpan(), _orthoTex, (uint)(i * mips), (uint)(m.TexSize * 4), 0);
            _orthoSRV = _device.CreateShaderResourceView(_orthoTex, ArrayViewDesc(m.Tiles.Length, mips));
            _ctx.GenerateMips(_orthoSRV);
            _orthoMeta = new Vector4(m.Tx0, m.Ty0, m.Nx, m.Ny);
        }

        /// <summary> decodes a JPEG (Windows imaging) into 1024^2 RGBA bytes; null if it cannot be read </summary>
        static byte[] DecodeJpegRgba(byte[] jpeg)
        {
            try {
                using var ms = new MemoryStream(jpeg);
                var dec = System.Windows.Media.Imaging.BitmapDecoder.Create(ms, System.Windows.Media.Imaging.BitmapCreateOptions.PreservePixelFormat,
                    System.Windows.Media.Imaging.BitmapCacheOption.OnLoad);
                System.Windows.Media.Imaging.BitmapSource src = dec.Frames[0];
                if (src.PixelWidth != MatTexSize || src.PixelHeight != MatTexSize)
                    src = new System.Windows.Media.Imaging.TransformedBitmap(src,
                        new System.Windows.Media.ScaleTransform((double)MatTexSize / src.PixelWidth, (double)MatTexSize / src.PixelHeight));
                var bgra = new System.Windows.Media.Imaging.FormatConvertedBitmap(src, System.Windows.Media.PixelFormats.Bgra32, null, 0);
                var px = new byte[MatTexSize * MatTexSize * 4];
                bgra.CopyPixels(px, MatTexSize * 4, 0);
                for (int i = 0; i < px.Length; i += 4) { (px[i], px[i + 2]) = (px[i + 2], px[i]); px[i + 3] = 255; }
                return px;
            } catch (Exception) { return null; }
        }

        /// <summary> uploads the CC0 material colour maps (a slot without a map stays mid-grey, which leaves the strata colour unchanged) </summary>
        public void SetSurfaceMaterials(SurfaceMaterialSet set)
        {
            _matSRV?.Dispose(); _matSRV = null;
            _matTex?.Dispose(); _matTex = null;
            if (_device == null || set == null) return;
            int layers = set.Jpeg.Length, mips = MipCount(MatTexSize);
            var pixels = new byte[layers][];
            bool any = false;
            for (int i = 0; i < layers; ++i) {
                pixels[i] = set.Jpeg[i] == null ? null : DecodeJpegRgba(set.Jpeg[i]);
                if (pixels[i] != null) any = true;
            }
            if (!any) return;
            EnsureTexSampler();
            var grey = new byte[MatTexSize * MatTexSize * 4];
            Array.Fill(grey, (byte)128);
            var desc = new Texture2DDescription {
                Width = MatTexSize, Height = MatTexSize, MipLevels = (uint)mips, ArraySize = (uint)layers,
                Format = Format.R8G8B8A8_UNorm, SampleDescription = new SampleDescription(1, 0),
                BindFlags = BindFlags.ShaderResource | BindFlags.RenderTarget, Usage = ResourceUsage.Default,
                MiscFlags = ResourceOptionFlags.GenerateMips
            };
            _matTex = _device.CreateTexture2D(desc);
            for (int i = 0; i < layers; ++i)
                _ctx.UpdateSubresource((pixels[i] ?? grey).AsSpan(), _matTex, (uint)(i * mips), (uint)(MatTexSize * 4), 0);
            _matSRV = _device.CreateShaderResourceView(_matTex, ArrayViewDesc(layers, mips));
            _ctx.GenerateMips(_matSRV);
            AerialDerivedMaterials = false;
        }

        /// <summary> Uploads RGBA8 material layers derived directly from the loaded NRW aerial orthophotos. </summary>
        public void SetSurfaceMaterialsRgba(byte[][] rgbaLayers, int size)
        {
            _matSRV?.Dispose(); _matSRV = null;
            _matTex?.Dispose(); _matTex = null;
            if (_device == null || rgbaLayers == null || rgbaLayers.Length == 0 || size < 16) return;
            int layers = rgbaLayers.Length, mips = MipCount(size);
            bool any = false;
            for (int i = 0; i < layers; ++i) if (rgbaLayers[i] != null && rgbaLayers[i].Length == size * size * 4) any = true;
            if (!any) return;
            EnsureTexSampler();
            var grey = new byte[size * size * 4];
            Array.Fill(grey, (byte)128);
            var desc = new Texture2DDescription {
                Width = (uint)size, Height = (uint)size, MipLevels = (uint)mips, ArraySize = (uint)layers,
                Format = Format.R8G8B8A8_UNorm, SampleDescription = new SampleDescription(1, 0),
                BindFlags = BindFlags.ShaderResource | BindFlags.RenderTarget, Usage = ResourceUsage.Default,
                MiscFlags = ResourceOptionFlags.GenerateMips
            };
            _matTex = _device.CreateTexture2D(desc);
            for (int i = 0; i < layers; ++i)
                _ctx.UpdateSubresource((rgbaLayers[i] ?? grey).AsSpan(), _matTex, (uint)(i * mips), (uint)(size * 4), 0);
            _matSRV = _device.CreateShaderResourceView(_matTex, ArrayViewDesc(layers, mips));
            _ctx.GenerateMips(_matSRV);
            AerialDerivedMaterials = true;
        }

        public void ClearClipMask()
        {
            _clipMaskSRV?.Dispose(); _clipMaskSRV = null;
            _clipMaskTex?.Dispose(); _clipMaskTex = null;
        }

        /// <summary> Uploads an R8_UNorm terrain clip mask (size x size, 255 inside OSM outline, 0 outside). </summary>
        public void SetTerrainClipMask(byte[] mask, int size)
        {
            ClearClipMask();
            if (_device == null || mask == null || size < 16 || mask.Length != size * size) return;
            EnsureTexSampler();
            var desc = new Texture2DDescription {
                Width = (uint)size, Height = (uint)size, MipLevels = 1, ArraySize = 1,
                Format = Format.R8_UNorm, SampleDescription = new SampleDescription(1, 0),
                BindFlags = BindFlags.ShaderResource, Usage = ResourceUsage.Default
            };
            _clipMaskTex = _device.CreateTexture2D(desc);
            _ctx.UpdateSubresource(mask.AsSpan(), _clipMaskTex, 0, (uint)size, 0);
            _clipMaskSRV = _device.CreateShaderResourceView(_clipMaskTex);
        }

        void BindSurfaceTextures()
        {
            _ctx.PSSetShaderResource(4, _orthoSRV);
            _ctx.PSSetShaderResource(5, _matSRV);
            _ctx.PSSetShaderResource(6, _clipMaskSRV);
            if (_texSampler != null) _ctx.PSSetSampler(1, _texSampler);
        }

        public void SetTileStore(DgmTileStore store)
        {
            _store = store;
            ClearOrthophoto();
            ClearClipMask();
            ClearCutAtlasCache();
            UploadHeightArray();
            ExcX = store.WidthMetres * 0.5;
            ExcY = store.HeightMetres * 0.5;
            ExcZ = store.SampleHeight(ExcX, ExcY);
            ExcYaw = 0; ExcSlew = 0; ExcBoomPitch = 0;
            SetPreset("overview");
        }

        void ClearCutAtlasCache()
        {
            foreach (var b in _cutAtlasBatches) b.Dispose();
            _cutAtlasBatches.Clear();
            AtlasChunkCount = 0;
            AtlasChartCount = 0;
            AtlasTriangleCount = 0;
            AtlasBatchCount = 0;
        }

        /// <summary>
        /// Uploads an immutable pre-merged <see cref="BatchedCutAtlasSnapshot"/> produced by the background
        /// <see cref="CutAtlasWorker"/> into batched DX11 vertex/index buffers on the render thread.
        /// Never reads live simulation state and never runs <see cref="g3.UVAtlasGenerator"/>.
        /// </summary>
        public void ApplyCutAtlasSnapshot(BatchedCutAtlasSnapshot snapshot)
        {
            ClearCutAtlasCache();
            if (_device == null || snapshot == null || snapshot.Batches == null || snapshot.Batches.Length == 0)
                return;

            foreach (var batch in snapshot.Batches) {
                if (batch == null || batch.Positions == null || batch.Normals == null || batch.UVs == null || batch.Indices == null)
                    continue;
                int vLen = batch.Positions.Length;
                if (vLen == 0 || batch.Normals.Length != vLen || batch.UVs.Length != vLen || batch.Indices.Length == 0)
                    continue;
                var verts = new VertexPNUV[vLen];
                for (int k = 0; k < vLen; ++k)
                    verts[k] = new VertexPNUV { Pos = batch.Positions[k], Normal = batch.Normals[k], UV = batch.UVs[k] };
                _cutAtlasBatches.Add(new GpuCutAtlasBatch {
                    VB = _device.CreateBuffer(verts.AsSpan(), BindFlags.VertexBuffer),
                    IB = _device.CreateBuffer(batch.Indices.AsSpan(), BindFlags.IndexBuffer),
                    IndexCount = batch.Indices.Length
                });
            }
            AtlasBatchCount = _cutAtlasBatches.Count;
            if (AtlasBatchCount > 0) {
                AtlasChunkCount = snapshot.ChunkCount;
                AtlasChartCount = snapshot.ChartCount;
                AtlasTriangleCount = snapshot.TriangleCount;
            }
        }

        public void UpdateTileSlices(IReadOnlyList<int> tileIndices)
        {
            if (_store == null || _heightArray == null || tileIndices == null) return;
            foreach (int idx in tileIndices)
            {
                _ctx.UpdateSubresource(_store.Tiles[idx].AsSpan(), _heightArray, (uint)idx, (uint)(DgmTileStore.TileSize * 2), 0);
                UpdateDeltaSlice(idx);
            }
        }

        /// <summary>
        /// Uploads a precomputed tile height and delta slice produced on the background simulation thread
        /// without reading live tile arrays on the render thread.
        /// </summary>
        public void UploadPreparedTileSlice(PreparedTileSlice slice)
        {
            if (slice == null || _heightArray == null || slice.Heights == null) return;
            int idx = slice.TileIndex;
            if (_store == null || idx < 0 || idx >= _store.Tiles.Length) return;
            _ctx.UpdateSubresource(slice.Heights.AsSpan(), _heightArray, (uint)idx, (uint)(DgmTileStore.TileSize * 2), 0);
            if (_deltaArray != null && slice.Delta != null) {
                if (slice.HasDelta || _deltaTouched.Contains(idx)) {
                    _ctx.UpdateSubresource(slice.Delta.AsSpan(), _deltaArray, (uint)idx, (uint)(DgmTileStore.TileSize * 2), 0);
                    if (slice.HasDelta) _deltaTouched.Add(idx); else _deltaTouched.Remove(idx);
                }
            }
        }

        /// <summary> the height change of a tile against the original DGM for the difference view (CPU side in DgmTileStore.ComputeDeltaTile) </summary>
        void UpdateDeltaSlice(int idx)
        {
            if (_store == null || _deltaArray == null || _store.Original == null) return;
            bool any = _store.ComputeDeltaTile(idx, _deltaBuf);
            if (any || _deltaTouched.Contains(idx)) {
                _ctx.UpdateSubresource(_deltaBuf.AsSpan(), _deltaArray, (uint)idx, (uint)(DgmTileStore.TileSize * 2), 0);
                if (any) _deltaTouched.Add(idx); else _deltaTouched.Remove(idx);
            }
        }
        readonly HashSet<int> _deltaTouched = new HashSet<int>();

        public void SetExcavatorSpec(ExcavatorSpec spec)
        {
            _builtSpec = spec ?? ExcavatorSpec.Bagger288;
            RebuildExcavatorMeshes();
        }

        public void ClearExternalExcavatorModel()
        {
            _useExternalExcavator = false;
            DisposeExternalExcavatorBuffers();
        }

        public void SetExternalExcavatorModel(LoadedExcavatorModel model)
        {
            DisposeExternalExcavatorBuffers();
            if (model == null || _device == null) { _useExternalExcavator = false; return; }

            // Optionally decode first embedded baseColor texture (PNG/JPEG) via WPF BitmapDecoder to bake per-vertex albedo
            byte[] texBgra = null;
            int texW = 0, texH = 0;
            if (model.Images.Count > 0 && model.Images[0].Bytes != null && model.Images[0].Bytes.Length > 0) {
                try {
                    using var ms = new System.IO.MemoryStream(model.Images[0].Bytes);
                    var dec = System.Windows.Media.Imaging.BitmapDecoder.Create(ms,
                        System.Windows.Media.Imaging.BitmapCreateOptions.PreservePixelFormat,
                        System.Windows.Media.Imaging.BitmapCacheOption.OnLoad);
                    if (dec.Frames.Count > 0) {
                        var fmt = new System.Windows.Media.Imaging.FormatConvertedBitmap(dec.Frames[0], System.Windows.Media.PixelFormats.Bgra32, null, 0);
                        texW = fmt.PixelWidth;
                        texH = fmt.PixelHeight;
                        if (texW > 0 && texH > 0 && (long)texW * texH <= 16_777_216L) {
                            texBgra = new byte[texW * texH * 4];
                            fmt.CopyPixels(texBgra, texW * 4, 0);
                        }
                    }
                } catch { texBgra = null; }
            }

            void UploadPart(MachinePartKind kind, ref ID3D11Buffer vb, ref ID3D11Buffer ib, ref int count, out Vector3 pivot)
            {
                pivot = Vector3.Zero;
                count = 0;
                if (!model.Parts.TryGetValue(kind, out var part) || part == null || part.Vertices.Length == 0 || part.Indices.Length == 0)
                    return;
                pivot = part.Pivot;
                var verts = new VertexPNColor[part.Vertices.Length];
                for (int i = 0; i < part.Vertices.Length; ++i) {
                    var mv = part.Vertices[i];
                    Vector3 col = mv.Color;
                    if (texBgra != null) {
                        float u = mv.UV.X - MathF.Floor(mv.UV.X);
                        float v = mv.UV.Y - MathF.Floor(mv.UV.Y);
                        int px = Math.Clamp((int)(u * (texW - 1)), 0, texW - 1);
                        int py = Math.Clamp((int)(v * (texH - 1)), 0, texH - 1);
                        int o = (py * texW + px) * 4;
                        col *= new Vector3(texBgra[o + 2] / 255f, texBgra[o + 1] / 255f, texBgra[o] / 255f);
                    }
                    verts[i] = new VertexPNColor { Pos = mv.Pos, Normal = mv.Normal, Color = col };
                }
                vb = _device.CreateBuffer(verts.AsSpan(), BindFlags.VertexBuffer);
                ib = _device.CreateBuffer(part.Indices.AsSpan(), BindFlags.IndexBuffer);
                count = part.Indices.Length;
            }

            UploadPart(MachinePartKind.Undercarriage, ref _extUnderVB, ref _extUnderIB, ref _extUnderIdx, out _);
            UploadPart(MachinePartKind.Superstructure, ref _extSuperVB, ref _extSuperIB, ref _extSuperIdx, out _);
            UploadPart(MachinePartKind.Boom, ref _extBoomVB, ref _extBoomIB, ref _extBoomIdx, out _extBoomPivot);
            UploadPart(MachinePartKind.Wheel, ref _extWheelVB, ref _extWheelIB, ref _extWheelIdx, out _extWheelPivot);
            _extSplitTier = model.SplitTier;
            _useExternalExcavator = (_extUnderIdx + _extSuperIdx + _extBoomIdx + _extWheelIdx) > 0;
        }

        void DisposeExternalExcavatorBuffers()
        {
            _extUnderVB?.Dispose(); _extUnderIB?.Dispose(); _extUnderVB = null; _extUnderIB = null; _extUnderIdx = 0;
            _extSuperVB?.Dispose(); _extSuperIB?.Dispose(); _extSuperVB = null; _extSuperIB = null; _extSuperIdx = 0;
            _extBoomVB?.Dispose(); _extBoomIB?.Dispose(); _extBoomVB = null; _extBoomIB = null; _extBoomIdx = 0;
            _extWheelVB?.Dispose(); _extWheelIB?.Dispose(); _extWheelVB = null; _extWheelIB = null; _extWheelIdx = 0;
        }

        public void SetMachinePoses(
            bool showHeroExcavator,
            IReadOnlyList<ExcavatorPose> autoExcavators,
            IReadOnlyList<SpreaderPose> spreaders,
            IReadOnlyList<HopperPose> hoppers,
            IReadOnlyList<BridgePose> bridges)
        {
            ShowHeroExcavator = showHeroExcavator;
            _autoExcPoses = autoExcavators != null ? new List<ExcavatorPose>(autoExcavators) : new List<ExcavatorPose>();
            _spreaderPoses = spreaders != null ? new List<SpreaderPose>(spreaders) : new List<SpreaderPose>();
            _hopperPoses = hoppers != null ? new List<HopperPose>(hoppers) : new List<HopperPose>();
            _bridgePoses = bridges != null ? new List<BridgePose>(bridges) : new List<BridgePose>();
        }

        public void PlaceExcavator(double x, double y, float yaw)
        {
            AbortMotion();
            ExcX = x; ExcY = y; ExcYaw = yaw; ExcSlew = 0; ExcBoomPitch = 0;
        }

        // ------------------------------------------------------------------ motion API (awaited by the mining orchestrator)

        public Task<bool> DriveAlongAsync(IList<Vector2> pts, float? endHeading, bool keepSlew, float timelapseSeconds = 0f)
        {
            AbortMotion();
            _route = new List<Vector2>(pts);
            if (_route.Count == 0) return Task.FromResult(true);
            _ri = _route.Count > 1 ? 1 : 0;
            _endHeading = endHeading;
            _keepSlew = keepSlew;
            float len = 0; for (int i = 0; i + 1 < _route.Count; ++i) len += Vector2.Distance(_route[i], _route[i + 1]);
            _driveScale = timelapseSeconds > 0f && len > 100f ? MathF.Max(TimeScale, len / (DriveSpeed * timelapseSeconds)) : 0f;
            _chase = _driveScale > 0f;
            _driveTcs = new TaskCompletionSource<bool>();
            return _driveTcs.Task;
        }

        public Task<bool> PlaySwingsAsync(IEnumerable<SwingSeg> segs)
        {
            AbortMotion();
            _swings.Clear();
            foreach (var s in segs) _swings.Enqueue(s);
            if (_swings.Count == 0) return Task.FromResult(true);
            _cur = _swings.Dequeue();
            _segT = 0;
            _swingTcs = new TaskCompletionSource<bool>();
            return _swingTcs.Task;
        }

        public void AbortMotion()
        {
            _chase = false; _driveScale = 0f;
            var d = _driveTcs; _driveTcs = null;
            var s = _swingTcs; _swingTcs = null;
            _swings.Clear();
            d?.TrySetResult(false);
            s?.TrySetResult(false);
        }

        // ------------------------------------------------------------------ overlay (marks, route, planned stands)

        public void SetOverlay(IReadOnlyList<OverlayRod> rods, IReadOnlyList<OverlayBox> boxes)
        {
            _ovVB?.Dispose(); _ovIB?.Dispose(); _ovVB = null; _ovIB = null; _ovIdx = 0;
            if (_device == null) return;
            var v = new List<VertexPNColor>(); var idx = new List<uint>();
            if (rods != null) foreach (var r in rods) AddRod(v, idx, r.A, r.B, r.Width, r.Color);
            if (boxes != null) foreach (var b in boxes) AddBox(v, idx, b.Center, b.Size, b.Color);
            if (idx.Count == 0) return;
            _ovIdx = idx.Count;
            _ovVB = _device.CreateBuffer(v.ToArray().AsSpan(), BindFlags.VertexBuffer);
            _ovIB = _device.CreateBuffer(idx.ToArray().AsSpan(), BindFlags.IndexBuffer);
        }

        public void SetSection(SubsurfaceMesh m)
        {
            _secVB?.Dispose(); _secIB?.Dispose(); _secVB = null; _secIB = null; _secIdx = 0;
            if (_device == null || m == null || m.Indices.Length == 0) return;
            var v = new VertexPNColor[m.Positions.Length];
            for (int i = 0; i < v.Length; ++i) v[i] = new VertexPNColor { Pos = m.Positions[i], Normal = Vector3.UnitZ, Color = m.Colors[i] };
            _secIdx = m.Indices.Length;
            _secVB = _device.CreateBuffer(v.AsSpan(), BindFlags.VertexBuffer);
            _secIB = _device.CreateBuffer(m.Indices.AsSpan(), BindFlags.IndexBuffer);
        }

        ID3D11Buffer _cutFaceVB, _cutFaceIB, _cutPlaneCB;
        int _cutFaceIdx;
        Vector2 _cutNormal;
        float _cutOffset;

        /// <summary> shows the cut face in the plane <c>dot(xy, normal) = offset</c> and hides the ground on the camera's side of it </summary>
        public void SetGroundCut(SubsurfaceMesh m, Vector2 normal, float offset)
        {
            ClearGroundCut();
            if (_device == null || m == null || m.Indices.Length == 0) return;
            var v = new VertexPNColor[m.Positions.Length];
            for (int i = 0; i < v.Length; ++i) v[i] = new VertexPNColor { Pos = m.Positions[i], Normal = Vector3.UnitZ, Color = m.Colors[i] };
            _cutNormal = normal;
            _cutOffset = offset;
            _cutFaceVB = _device.CreateBuffer(v.AsSpan(), BindFlags.VertexBuffer);
            _cutFaceIB = _device.CreateBuffer(m.Indices.AsSpan(), BindFlags.IndexBuffer);
            _cutFaceIdx = m.Indices.Length;
        }

        public void ClearGroundCut()
        {
            _cutFaceVB?.Dispose(); _cutFaceIB?.Dispose(); _cutFaceVB = null; _cutFaceIB = null; _cutFaceIdx = 0;
        }

        /// <summary> binds the clip plane of the terrain shaders for this frame's camera </summary>
        void BindCutPlane(Vector3 camPos)
        {
            float side = Vector2.Dot(new Vector2(camPos.X, camPos.Y), _cutNormal) >= _cutOffset ? 1f : -1f;
            var plane = new Vector4(side * _cutNormal.X, side * _cutNormal.Y, side * _cutOffset, _cutFaceIdx > 0 ? 1f : 0f);
            _cutPlaneCB ??= _device.CreateBuffer((uint)Marshal.SizeOf<Vector4>(), BindFlags.ConstantBuffer);
            _ctx.UpdateSubresource(plane, _cutPlaneCB);
            _ctx.PSSetConstantBuffer(1, _cutPlaneCB);
        }

        public void SetSubsurface(SubsurfaceMesh m)
        {
            _ssVB?.Dispose(); _ssIB?.Dispose(); _ssVB = null; _ssIB = null; _ssIdx = 0;
            if (_device == null || m == null || m.Indices.Length == 0) return;
            var v = new VertexPNColor[m.Positions.Length];
            for (int i = 0; i < v.Length; ++i) v[i] = new VertexPNColor { Pos = m.Positions[i], Normal = Vector3.UnitZ, Color = m.Colors[i] };
            _ssIdx = m.Indices.Length;
            _ssVB = _device.CreateBuffer(v.AsSpan(), BindFlags.VertexBuffer);
            _ssIB = _device.CreateBuffer(m.Indices.AsSpan(), BindFlags.IndexBuffer);
        }

        public void SetWaterTable(SubsurfaceMesh m)
        {
            _wtVB?.Dispose(); _wtIB?.Dispose(); _wtVB = null; _wtIB = null; _wtIdx = 0;
            if (_device == null || m == null || m.Indices.Length == 0) return;
            var v = new VertexPNColor[m.Positions.Length];
            for (int i = 0; i < v.Length; ++i) v[i] = new VertexPNColor { Pos = m.Positions[i], Normal = Vector3.UnitZ, Color = m.Colors[i] };
            _wtIdx = m.Indices.Length;
            _wtVB = _device.CreateBuffer(v.AsSpan(), BindFlags.VertexBuffer);
            _wtIB = _device.CreateBuffer(m.Indices.AsSpan(), BindFlags.IndexBuffer);
        }

        public void SetDrawdownMap(SubsurfaceMesh m)
        {
            _ddVB?.Dispose(); _ddIB?.Dispose(); _ddVB = null; _ddIB = null; _ddIdx = 0;
            if (_device == null || m == null || m.Indices.Length == 0) return;
            var v = new VertexPNColor[m.Positions.Length];
            for (int i = 0; i < v.Length; ++i) v[i] = new VertexPNColor { Pos = m.Positions[i], Normal = Vector3.UnitZ, Color = m.Colors[i] };
            _ddIdx = m.Indices.Length;
            _ddVB = _device.CreateBuffer(v.AsSpan(), BindFlags.VertexBuffer);
            _ddIB = _device.CreateBuffer(m.Indices.AsSpan(), BindFlags.IndexBuffer);
        }

        public void SetSlipSurface(SubsurfaceMesh m)
        {
            _slipVB?.Dispose(); _slipIB?.Dispose(); _slipVB = null; _slipIB = null; _slipIdx = 0;
            if (_device == null || m == null || m.Indices.Length == 0) return;
            var v = new VertexPNColor[m.Positions.Length];
            for (int i = 0; i < v.Length; ++i) v[i] = new VertexPNColor { Pos = m.Positions[i], Normal = Vector3.UnitZ, Color = m.Colors[i] };
            _slipIdx = m.Indices.Length;
            _slipVB = _device.CreateBuffer(v.AsSpan(), BindFlags.VertexBuffer);
            _slipIB = _device.CreateBuffer(m.Indices.AsSpan(), BindFlags.IndexBuffer);
        }

        public void SetCertifiedSlope(SubsurfaceMesh m)
        {
            _certVB?.Dispose(); _certIB?.Dispose(); _certVB = null; _certIB = null; _certIdx = 0;
            if (_device == null || m == null || m.Indices.Length == 0) return;
            var v = new VertexPNColor[m.Positions.Length];
            for (int i = 0; i < v.Length; ++i) v[i] = new VertexPNColor { Pos = m.Positions[i], Normal = Vector3.UnitZ, Color = m.Colors[i] };
            _certIdx = m.Indices.Length;
            _certVB = _device.CreateBuffer(v.AsSpan(), BindFlags.VertexBuffer);
            _certIB = _device.CreateBuffer(m.Indices.AsSpan(), BindFlags.IndexBuffer);
        }

        public void SetPitLake(SubsurfaceMesh m)
        {
            _lakeVB?.Dispose(); _lakeIB?.Dispose(); _lakeVB = null; _lakeIB = null; _lakeIdx = 0;
            if (_device == null || m == null || m.Indices.Length == 0) return;
            var v = new VertexPNColor[m.Positions.Length];
            for (int i = 0; i < v.Length; ++i) v[i] = new VertexPNColor { Pos = m.Positions[i], Normal = Vector3.UnitZ, Color = m.Colors[i] };
            _lakeIdx = m.Indices.Length;
            _lakeVB = _device.CreateBuffer(v.AsSpan(), BindFlags.VertexBuffer);
            _lakeIB = _device.CreateBuffer(m.Indices.AsSpan(), BindFlags.IndexBuffer);
        }

        public void SetPitLakeBackfill(SubsurfaceMesh m)
        {
            _lakeDumpVB?.Dispose(); _lakeDumpIB?.Dispose(); _lakeDumpVB = null; _lakeDumpIB = null; _lakeDumpIdx = 0;
            if (_device == null || m == null || m.Indices.Length == 0) return;
            var normals = new Vector3[m.Positions.Length];
            for (int i = 0; i + 2 < m.Indices.Length; i += 3) {
                uint ia = m.Indices[i], ib = m.Indices[i + 1], ic = m.Indices[i + 2];
                Vector3 n = Vector3.Cross(m.Positions[ib] - m.Positions[ia], m.Positions[ic] - m.Positions[ia]);
                if (n.Z < 0f) n = -n;
                normals[ia] += n; normals[ib] += n; normals[ic] += n;
            }
            var v = new VertexPNColor[m.Positions.Length];
            for (int i = 0; i < v.Length; ++i) {
                float len = normals[i].Length();
                v[i] = new VertexPNColor { Pos = m.Positions[i], Normal = len > 1e-6f ? normals[i] / len : Vector3.UnitZ, Color = m.Colors[i] };
            }
            _lakeDumpIdx = m.Indices.Length;
            _lakeDumpVB = _device.CreateBuffer(v.AsSpan(), BindFlags.VertexBuffer);
            _lakeDumpIB = _device.CreateBuffer(m.Indices.AsSpan(), BindFlags.IndexBuffer);
        }

        public void SetSubsidenceMap(SubsurfaceMesh m)
        {
            _subVB?.Dispose(); _subIB?.Dispose(); _subVB = null; _subIB = null; _subIdx = 0;
            if (_device == null || m == null || m.Indices.Length == 0) return;
            var v = new VertexPNColor[m.Positions.Length];
            for (int i = 0; i < v.Length; ++i) v[i] = new VertexPNColor { Pos = m.Positions[i], Normal = Vector3.UnitZ, Color = m.Colors[i] };
            _subIdx = m.Indices.Length;
            _subVB = _device.CreateBuffer(v.AsSpan(), BindFlags.VertexBuffer);
            _subIB = _device.CreateBuffer(m.Indices.AsSpan(), BindFlags.IndexBuffer);
        }

        public void SetDesignSurface(SubsurfaceMesh m)
        {
            _designVB?.Dispose(); _designIB?.Dispose(); _designVB = null; _designIB = null; _designIdx = 0;
            if (_device == null || m == null || m.Indices.Length == 0) return;
            var v = new VertexPNColor[m.Positions.Length];
            for (int i = 0; i < v.Length; ++i) v[i] = new VertexPNColor { Pos = m.Positions[i], Normal = Vector3.UnitZ, Color = m.Colors[i] };
            _designVB = _device.CreateBuffer(v.AsSpan(), BindFlags.VertexBuffer);
            _designIB = _device.CreateBuffer(m.Indices.AsSpan(), BindFlags.IndexBuffer);
            _designIdx = m.Indices.Length;
        }

        public void SetPushbackPhases(SubsurfaceMesh m)
        {
            _pushVB?.Dispose(); _pushIB?.Dispose(); _pushVB = null; _pushIB = null; _pushIdx = 0;
            if (_device == null || m == null || m.Indices.Length == 0) return;
            var v = new VertexPNColor[m.Positions.Length];
            for (int i = 0; i < v.Length; ++i) v[i] = new VertexPNColor { Pos = m.Positions[i], Normal = Vector3.UnitZ, Color = m.Colors[i] };
            _pushVB = _device.CreateBuffer(v.AsSpan(), BindFlags.VertexBuffer);
            _pushIB = _device.CreateBuffer(m.Indices.AsSpan(), BindFlags.IndexBuffer);
            _pushIdx = m.Indices.Length;
        }

        public void SetRadarOverlay(SubsurfaceMesh m)
        {
            _radarVB?.Dispose(); _radarIB?.Dispose(); _radarVB = null; _radarIB = null; _radarIdx = 0;
            if (_device == null || m == null || m.Indices.Length == 0) return;
            var v = new VertexPNColor[m.Positions.Length];
            for (int i = 0; i < v.Length; ++i) v[i] = new VertexPNColor { Pos = m.Positions[i], Normal = Vector3.UnitZ, Color = m.Colors[i] };
            _radarVB = _device.CreateBuffer(v.AsSpan(), BindFlags.VertexBuffer);
            _radarIB = _device.CreateBuffer(m.Indices.AsSpan(), BindFlags.IndexBuffer);
            _radarIdx = m.Indices.Length;
        }

        /// <summary> Uploads a reconstructed LiDAR / scan DMesh3 (in UTM coordinates) as a 3D overlay coloured by height difference vs the loaded DGM. </summary>
        public void SetScanSurface(g3.DMesh3 mesh, double originE, double originN, DgmTileStore store)
        {
            _scanVB?.Dispose(); _scanWireVB?.Dispose(); _scanIB?.Dispose();
            _scanVB = null; _scanWireVB = null; _scanIB = null; _scanIdx = 0;
            if (_device == null || mesh == null || mesh.TriangleCount == 0) return;
            int triCount = mesh.TriangleCount;
            var verts = new VertexPNColor[triCount * 3];
            var wireVerts = new VertexPNColor[triCount * 3];
            var indices = new uint[triCount * 3];
            var wireColor = new Vector3(0.06f, 0.14f, 0.24f);
            int k = 0;
            foreach (int tid in mesh.TriangleIndices()) {
                g3.Index3i t = mesh.GetTriangle(tid);
                g3.Vector3d da = mesh.GetVertex(t.a), db = mesh.GetVertex(t.b), dc = mesh.GetVertex(t.c);
                var pa = new Vector3((float)(da.x - originE), (float)(da.y - originN), (float)da.z + 0.25f);
                var pb = new Vector3((float)(db.x - originE), (float)(db.y - originN), (float)db.z + 0.25f);
                var pc = new Vector3((float)(dc.x - originE), (float)(dc.y - originN), (float)dc.z + 0.25f);
                var n = Vector3.Cross(pb - pa, pc - pa);
                float len = n.Length();
                n = len > 1e-6f ? n / len : Vector3.UnitZ;
                if (n.Z < 0f && MathF.Abs(n.Z) > 0.25f) n = -n;
                Vector3 ColorFor(Vector3 p, double rawZ) {
                    if (store == null) return new Vector3(0.15f, 0.82f, 0.90f);
                    float dgmZ = store.SampleHeight(p.X, p.Y);
                    float dz = (float)(rawZ - dgmZ);
                    if (MathF.Abs(dz) < 0.35f) return new Vector3(0.15f, 0.82f, 0.88f);   // matches DGM: cyan-teal
                    float s = Math.Clamp((MathF.Abs(dz) - 0.35f) / 6.0f, 0f, 1f);
                    return dz > 0f
                        ? Vector3.Lerp(new Vector3(0.95f, 0.78f, 0.20f), new Vector3(0.95f, 0.28f, 0.10f), s)   // higher than DGM: amber -> red-orange
                        : Vector3.Lerp(new Vector3(0.25f, 0.60f, 0.95f), new Vector3(0.55f, 0.18f, 0.92f), s);  // lower than DGM: blue -> violet
                }
                verts[k] = new VertexPNColor { Pos = pa, Normal = n, Color = ColorFor(pa, da.z) };
                wireVerts[k] = new VertexPNColor { Pos = pa + new Vector3(0, 0, 0.04f), Normal = Vector3.UnitZ, Color = wireColor };
                indices[k] = (uint)k; k++;
                verts[k] = new VertexPNColor { Pos = pb, Normal = n, Color = ColorFor(pb, db.z) };
                wireVerts[k] = new VertexPNColor { Pos = pb + new Vector3(0, 0, 0.04f), Normal = Vector3.UnitZ, Color = wireColor };
                indices[k] = (uint)k; k++;
                verts[k] = new VertexPNColor { Pos = pc, Normal = n, Color = ColorFor(pc, dc.z) };
                wireVerts[k] = new VertexPNColor { Pos = pc + new Vector3(0, 0, 0.04f), Normal = Vector3.UnitZ, Color = wireColor };
                indices[k] = (uint)k; k++;
            }
            _scanIdx = k;
            _scanVB = _device.CreateBuffer(verts.AsSpan(0, k), BindFlags.VertexBuffer);
            _scanWireVB = _device.CreateBuffer(wireVerts.AsSpan(0, k), BindFlags.VertexBuffer);
            _scanIB = _device.CreateBuffer(indices.AsSpan(0, k), BindFlags.IndexBuffer);
        }

        public void SetConveyorGeometry(IReadOnlyList<(List<Vector2> pts, bool isShiftable, bool isCoal)> flights, Vector3? bandverteilerPos, bool hasActiveFlow)
        {
            _bvPos = bandverteilerPos;
            _hasActiveFlow = hasActiveFlow;
            _convVB?.Dispose(); _convIB?.Dispose(); _convVB = null; _convIB = null; _convIdx = 0;
            if (_device == null || _store == null || flights == null || flights.Count == 0) return;

            var v = new List<VertexPNColor>();
            var idx = new List<uint>();
            var beltCol = new Vector3(0.10f, 0.11f, 0.13f);
            var steelCol = new Vector3(0.45f, 0.48f, 0.54f);
            var shiftRailCol = new Vector3(0.22f, 0.74f, 0.88f);
            var coalRailCol = new Vector3(0.88f, 0.65f, 0.10f);
            var sleeperCol = new Vector3(0.32f, 0.34f, 0.38f);

            foreach (var (pts, isShiftable, isCoal) in flights) {
                if (pts == null || pts.Count < 2) continue;
                Vector3 railCol = isCoal ? coalRailCol : isShiftable ? shiftRailCol : steelCol;
                for (int i = 0; i + 1 < pts.Count; ++i) {
                    Vector2 a2 = pts[i], b2 = pts[i + 1];
                    float len = Vector2.Distance(a2, b2);
                    if (len < 1f) continue;
                    int segs = Math.Max(1, (int)MathF.Ceiling(len / 28f));
                    Vector2 dir = (b2 - a2) / len;
                    Vector2 right = new Vector2(dir.Y, -dir.X);
                    for (int k = 0; k < segs; ++k) {
                        Vector2 p0 = Vector2.Lerp(a2, b2, (float)k / segs);
                        Vector2 p1 = Vector2.Lerp(a2, b2, (float)(k + 1) / segs);
                        float z0 = _store.SampleHeight(p0.X, p0.Y) + 2.6f;
                        float z1 = _store.SampleHeight(p1.X, p1.Y) + 2.6f;
                        var a3 = new Vector3(p0.X, p0.Y, z0);
                        var b3 = new Vector3(p1.X, p1.Y, z1);
                        AddBeam(v, idx, a3, b3, 2.8f, 0.65f, beltCol);
                        AddRod(v, idx, a3 + new Vector3(right.X * 1.9f, right.Y * 1.9f, 0.1f), b3 + new Vector3(right.X * 1.9f, right.Y * 1.9f, 0.1f), 0.55f, railCol);
                        AddRod(v, idx, a3 - new Vector3(right.X * 1.9f, right.Y * 1.9f, -0.1f), b3 - new Vector3(right.X * 1.9f, right.Y * 1.9f, -0.1f), 0.55f, railCol);
                        // Ground sleepers & steel frame support every ~28 m
                        AddBeam(v, idx,
                            new Vector3(p0.X - right.X * 3.2f, p0.Y - right.Y * 3.2f, z0 - 1.2f),
                            new Vector3(p0.X + right.X * 3.2f, p0.Y + right.Y * 3.2f, z0 - 1.2f),
                            1.1f, 0.9f, sleeperCol);
                    }
                }
            }

            if (idx.Count == 0) return;
            _convIdx = idx.Count;
            _convVB = _device.CreateBuffer(v.ToArray().AsSpan(), BindFlags.VertexBuffer);
            _convIB = _device.CreateBuffer(idx.ToArray().AsSpan(), BindFlags.IndexBuffer);
        }

        public void SetTransparentVolumes(IReadOnlyList<OverlaySector> sectors, IReadOnlyList<OverlayBox> boxes = null)
        {
            _volVB?.Dispose(); _volIB?.Dispose(); _volVB = null; _volIB = null; _volIdx = 0;
            if (_device == null) return;
            var v = new List<VertexPNColor>(); var idx = new List<uint>();
            if (sectors != null) foreach (var s in sectors) AddSectorFrustum(v, idx, s);
            if (boxes != null) foreach (var b in boxes) AddBox(v, idx, b.Center, b.Size, b.Color);
            if (idx.Count == 0) return;
            _volIdx = idx.Count;
            _volVB = _device.CreateBuffer(v.ToArray().AsSpan(), BindFlags.VertexBuffer);
            _volIB = _device.CreateBuffer(idx.ToArray().AsSpan(), BindFlags.IndexBuffer);
        }

        static void AddSectorFrustum(List<VertexPNColor> v, List<uint> idx, OverlaySector s)
        {
            const int segs = 16;
            float rMax = s.ROut + (s.TanBatter > 0.05f ? MathF.Min(s.MaxWindow / s.TanBatter, 80f) : 0f);
            float zBot = s.FloorZ, zTop = s.FloorZ + s.MaxWindow;
            uint baseV = (uint)v.Count;

            for (int k = 0; k <= segs; ++k) {
                float a = s.Axis - s.Lo + (s.Lo + s.Hi) * ((float)k / segs);
                float ca = MathF.Cos(a), sa = MathF.Sin(a);
                Vector3 nOut = new Vector3(ca, sa, 0.25f);
                nOut = Vector3.Normalize(nOut);
                v.Add(new VertexPNColor { Pos = new Vector3(s.Pivot.X + ca * s.RIn, s.Pivot.Y + sa * s.RIn, zBot), Normal = -nOut, Color = s.Color });
                v.Add(new VertexPNColor { Pos = new Vector3(s.Pivot.X + ca * s.RIn, s.Pivot.Y + sa * s.RIn, zTop), Normal = Vector3.UnitZ, Color = s.Color });
                v.Add(new VertexPNColor { Pos = new Vector3(s.Pivot.X + ca * s.ROut, s.Pivot.Y + sa * s.ROut, zBot), Normal = -Vector3.UnitZ, Color = s.Color });
                v.Add(new VertexPNColor { Pos = new Vector3(s.Pivot.X + ca * rMax, s.Pivot.Y + sa * rMax, zTop), Normal = nOut, Color = s.Color });
            }

            void Quad(uint a, uint b, uint c, uint d) { idx.Add(a); idx.Add(b); idx.Add(c); idx.Add(a); idx.Add(c); idx.Add(d); }
            for (int k = 0; k < segs; ++k) {
                uint i0 = baseV + (uint)(k * 4), i1 = baseV + (uint)((k + 1) * 4);
                Quad(i0 + 1, i0 + 3, i1 + 3, i1 + 1); // top
                Quad(i0 + 2, i0 + 0, i1 + 0, i1 + 2); // bottom
                Quad(i0 + 3, i0 + 2, i1 + 2, i1 + 3); // outer batter wall
                Quad(i0 + 0, i0 + 1, i1 + 1, i1 + 0); // inner arc wall
            }
            Quad(baseV + 0, baseV + 2, baseV + 3, baseV + 1);
            uint last = baseV + (uint)(segs * 4);
            Quad(last + 2, last + 0, last + 1, last + 3);
        }

        // ------------------------------------------------------------------ picking / camera

        bool TryGetRawControlledPose(out double ex, out double ey, out double ez, out float eyaw, out float epitch, out float eroll, out float eslew, out float ebpitch, out float ewspin)
        {
            if (ControlledExcavatorIndex >= 0 && ControlledExcavatorIndex < _autoExcPoses.Count) {
                var ep = _autoExcPoses[ControlledExcavatorIndex];
                ex = ep.Pos.X; ey = ep.Pos.Y; ez = ep.Z;
                eyaw = ep.Yaw; eslew = ep.BoomSlew; ebpitch = ep.BoomPitch; ewspin = ep.WheelSpin;
                epitch = 0f; eroll = 0f;
                if (_store != null) {
                    float c = MathF.Cos(ep.Yaw), s = MathF.Sin(ep.Yaw);
                    float zf = _store.SampleHeight(ep.Pos.X + c * 24f, ep.Pos.Y + s * 24f);
                    float zb = _store.SampleHeight(ep.Pos.X - c * 24f, ep.Pos.Y - s * 24f);
                    float zl = _store.SampleHeight(ep.Pos.X - s * 20f, ep.Pos.Y + c * 20f);
                    float zr = _store.SampleHeight(ep.Pos.X + s * 20f, ep.Pos.Y - c * 20f);
                    epitch = MathF.Atan2(zf - zb, 48f);
                    eroll = MathF.Atan2(zl - zr, 40f);
                }
                return true;
            }
            if (_autoExcPoses.Count > 0 && !ShowHeroExcavator) {
                var ep = _autoExcPoses[0];
                ex = ep.Pos.X; ey = ep.Pos.Y; ez = ep.Z;
                eyaw = ep.Yaw; eslew = ep.BoomSlew; ebpitch = ep.BoomPitch; ewspin = ep.WheelSpin;
                epitch = 0f; eroll = 0f;
                return true;
            }
            ex = ExcX; ey = ExcY; ez = ExcZ;
            eyaw = ExcYaw; epitch = ExcPitch; eroll = ExcRoll; eslew = ExcSlew; ebpitch = ExcBoomPitch; ewspin = ExcWheelSpin;
            return true;
        }

        bool TryGetControlledPose(out double ex, out double ey, out double ez, out float eyaw, out float epitch, out float eroll, out float eslew, out float ebpitch)
        {
            if (EgoControlActive && _egoVisInit) {
                ex = _egoVisX; ey = _egoVisY; ez = _egoVisZ;
                eyaw = _egoVisYaw; epitch = _egoVisPitch; eroll = _egoVisRoll; eslew = _egoVisSlew; ebpitch = _egoVisBoomPitch;
                return true;
            }
            return TryGetRawControlledPose(out ex, out ey, out ez, out eyaw, out epitch, out eroll, out eslew, out ebpitch, out _);
        }

        void GetActiveCamera(out Vector3 camPos, out Vector3 camTarget, out float fovRad, out float nearM, out Vector3 focusCenter)
        {
            if (CameraMode != ViewportCameraMode.Orbit && TryGetControlledPose(out double ex, out double ey, out double ez, out float eyaw, out float epitch, out float eroll, out float eslew, out float ebpitch)) {
                var tf = ExcavatorWheelKinematics.ComputeTransforms(_builtSpec, ex, ey, ez, eyaw, epitch, eroll, eslew, ebpitch, 0f);
                Matrix4x4 superWorld = tf.SuperstructureWorld;
                Matrix4x4 boomWorld = tf.BoomWorld;

                if (CameraMode == ViewportCameraMode.Cab) {
                    // Eye at boom-tip cantilevered operator cabin, turning with superstructure slew & boom pitch
                    Vector3 relHub = tf.BoomRelHubLocal;
                    Vector3 eyeLocal = relHub + new Vector3(-7.4f, 7.6f, 4.2f);
                    float yawLocal = CabLookYaw - 0.12f;
                    float pitchLocal = CabLookPitch - 0.08f;
                    Vector3 fwdLocal = new Vector3(
                        MathF.Cos(pitchLocal) * MathF.Cos(yawLocal),
                        MathF.Cos(pitchLocal) * MathF.Sin(yawLocal),
                        MathF.Sin(pitchLocal));
                    camPos = Vector3.Transform(eyeLocal, boomWorld);
                    Vector3 lookWorld = Vector3.Normalize(Vector3.TransformNormal(fwdLocal, boomWorld));
                    camTarget = camPos + lookWorld * 60f;
                    fovRad = 70f * MathF.PI / 180f;
                    nearM = 0.5f;
                    focusCenter = Vector3.Transform(relHub, boomWorld);
                    return;
                }

                // Chase camera: orbits 360 deg around the controlled superstructure via mouse drag (and mouse-wheel zoom)
                Vector3 pivotLocal = new Vector3(12f, 0f, 22f);
                float cP = MathF.Cos(ChasePitchRad), sP = MathF.Sin(ChasePitchRad);
                float cY = MathF.Cos(ChaseYawOffset), sY = MathF.Sin(ChaseYawOffset);
                Vector3 offsetLocal = new Vector3(-cP * cY, -cP * sY, sP) * ChaseDistM;
                camPos = Vector3.Transform(pivotLocal + offsetLocal, superWorld);
                var hSnap = _liveEgoHeightSnap;
                if (hSnap != null) {
                    float gz = hSnap.SampleHeight(camPos.X, camPos.Y);
                    if (camPos.Z < gz + 4f) camPos.Z = gz + 4f;
                }
                camTarget = Vector3.Transform(new Vector3(28f, 0f, 18f), superWorld);
                fovRad = MathF.PI / 3f;
                nearM = 0.5f;
                focusCenter = new Vector3((float)ex, (float)ey, (float)ez + 15f);
                return;
            }

            camPos = Target - LookDir() * OrbitDist;
            camTarget = Target;
            fovRad = MathF.PI / 3f;
            nearM = MathF.Max(0.5f, OrbitDist * 0.002f);
            focusCenter = Target;
        }

        bool TryPick(int x, int y, out Vector3 hit)
        {
            hit = default;
            if (_store == null) return false;
            GetActiveCamera(out Vector3 camPos, out Vector3 camTarget, out float fovRad, out float nearM, out _);
            _frameCamPos = camPos;
            _frameFogDist = _store != null ? (float)_store.WidthMetres * 1.4f : 14000f;
            GetViewProj(camPos, camTarget, fovRad, nearM, out Matrix4x4 view, out Matrix4x4 proj);
            if (!Matrix4x4.Invert(view * proj, out Matrix4x4 invVP)) return false;
            float nx = (2f * x / _width) - 1f;
            float ny = 1f - (2f * y / _height);
            Vector4 pNear = Vector4.Transform(new Vector4(nx, ny, 0f, 1f), invVP);
            Vector4 pFar = Vector4.Transform(new Vector4(nx, ny, 1f, 1f), invVP);
            Vector3 near3 = new Vector3(pNear.X, pNear.Y, pNear.Z) / pNear.W;
            Vector3 far3 = new Vector3(pFar.X, pFar.Y, pFar.Z) / pFar.W;
            Vector3 dir = Vector3.Normalize(far3 - near3);
            return _store.Raycast(camPos, dir, out hit);
        }

        Vector3 LookDir() => new Vector3(MathF.Cos(Pitch) * MathF.Cos(Yaw), MathF.Cos(Pitch) * MathF.Sin(Yaw), MathF.Sin(Pitch));

        void GetViewProj(Vector3 camPos, Vector3 camTarget, float fovRad, float nearM, out Matrix4x4 view, out Matrix4x4 proj)
        {
            view = Matrix4x4.CreateLookAt(camPos, camTarget, Vector3.UnitZ);
            float far = MathF.Max(15000f, OrbitDist * 6f);
            proj = Matrix4x4.CreatePerspectiveFieldOfView(fovRad, (float)_width / _height, MathF.Max(0.5f, nearM), far);
        }

        // ------------------------------------------------------------------ D3D11 setup

        void InitD3D11()
        {
            D3D11.D3D11CreateDevice(null, DriverType.Hardware, DeviceCreationFlags.BgraSupport, new[] { FeatureLevel.Level_11_0 }, out _device, out _, out _ctx);
            using var dxgiDev = _device.QueryInterface<IDXGIDevice>();
            using var adapter = dxgiDev.GetAdapter();
            using var factory = adapter.GetParent<IDXGIFactory2>();
            var scDesc = new SwapChainDescription1 {
                Width = (uint)_width, Height = (uint)_height, Format = Format.B8G8R8A8_UNorm,
                SampleDescription = new SampleDescription(1, 0), BufferUsage = Usage.RenderTargetOutput,
                BufferCount = 2, SwapEffect = SwapEffect.FlipDiscard
            };
            _swapChain = factory.CreateSwapChainForHwnd(_device, _hwnd, scDesc);
            CreateRenderTargets();

            var tvs = Compiler.Compile(TerrainHlsl, "VSMain", "terrain.hlsl", "vs_5_0");
            var tps = Compiler.Compile(TerrainHlsl, "PSMain", "terrain.hlsl", "ps_5_0");
            _terrainVS = _device.CreateVertexShader(tvs.Span);
            _terrainPS = _device.CreatePixelShader(tps.Span);
            _terrainLayout = _device.CreateInputLayout(new[] { new InputElementDescription("POSITION", 0, Format.R32G32_Float, 0, 0) }, tvs.Span);

            var mvs = Compiler.Compile(MeshHlsl, "VSMain", "mesh.hlsl", "vs_5_0");
            var mps = Compiler.Compile(MeshHlsl, "PSMain", "mesh.hlsl", "ps_5_0");
            _meshVS = _device.CreateVertexShader(mvs.Span);
            _meshPS = _device.CreatePixelShader(mps.Span);
            _meshLayout = _device.CreateInputLayout(new[] {
                new InputElementDescription("POSITION", 0, Format.R32G32B32_Float, 0, 0),
                new InputElementDescription("NORMAL", 0, Format.R32G32B32_Float, 12, 0),
                new InputElementDescription("COLOR", 0, Format.R32G32B32_Float, 24, 0)
            }, mvs.Span);

            _terrainCB = _device.CreateBuffer((uint)Marshal.SizeOf<TerrainCB>(), BindFlags.ConstantBuffer);
            _meshCB = _device.CreateBuffer((uint)Marshal.SizeOf<MeshCB>(), BindFlags.ConstantBuffer);
            _shadowCB = _device.CreateBuffer((uint)Marshal.SizeOf<ShadowCB>(), BindFlags.ConstantBuffer);
            _cutAtlasCB = _device.CreateBuffer((uint)Marshal.SizeOf<CutAtlasCB>(), BindFlags.ConstantBuffer);
            var shVs = Compiler.Compile(ShadowHlsl, "VSMain", "shadow.hlsl", "vs_5_0");
            _shadowVS = _device.CreateVertexShader(shVs.Span);

            var cvs = Compiler.Compile(CutAtlasHlsl, "VSMain", "cutatlas.hlsl", "vs_5_0");
            var cps = Compiler.Compile(CutAtlasHlsl, "PSMain", "cutatlas.hlsl", "ps_5_0");
            _cutAtlasVS = _device.CreateVertexShader(cvs.Span);
            _cutAtlasPS = _device.CreatePixelShader(cps.Span);
            _cutAtlasLayout = _device.CreateInputLayout(new[] {
                new InputElementDescription("POSITION", 0, Format.R32G32B32_Float, 0, 0),
                new InputElementDescription("NORMAL", 0, Format.R32G32B32_Float, 12, 0),
                new InputElementDescription("TEXCOORD", 0, Format.R32G32_Float, 24, 0)
            }, cvs.Span);

            _rsTerrain = _device.CreateRasterizerState(new RasterizerDescription(CullMode.None, FillMode.Solid));
            _rsMesh = _device.CreateRasterizerState(new RasterizerDescription(CullMode.Back, FillMode.Solid) { FrontCounterClockwise = true });
            _rsNoCull = _device.CreateRasterizerState(new RasterizerDescription(CullMode.None, FillMode.Solid));
            _rsShadow = _device.CreateRasterizerState(new RasterizerDescription(CullMode.Back, FillMode.Solid) { FrontCounterClockwise = true, DepthBias = 800, SlopeScaledDepthBias = 2.0f });
            _rsCutAtlas = _device.CreateRasterizerState(new RasterizerDescription(CullMode.Back, FillMode.Solid) { FrontCounterClockwise = true, DepthBias = -32, SlopeScaledDepthBias = -1.5f });
            _rsWire = _device.CreateRasterizerState(new RasterizerDescription(CullMode.None, FillMode.Wireframe) { DepthBias = -48, SlopeScaledDepthBias = -2.0f });

            const int cutTexSize = 512;
            byte[] cutPixels = ExactCutAtlasBuilder.GenerateCutFaceTextureRgba(cutTexSize);
            var cutTexDesc = new Texture2DDescription {
                Width = cutTexSize, Height = cutTexSize, MipLevels = 1, ArraySize = 1,
                Format = Format.R8G8B8A8_UNorm, SampleDescription = new SampleDescription(1, 0),
                BindFlags = BindFlags.ShaderResource, Usage = ResourceUsage.Default
            };
            _cutTex = _device.CreateTexture2D(cutTexDesc);
            _ctx.UpdateSubresource(cutPixels.AsSpan(), _cutTex, 0, cutTexSize * 4, 0);
            _cutTexSRV = _device.CreateShaderResourceView(_cutTex);
            _cutSampler = _device.CreateSamplerState(new SamplerDescription(
                Filter.MinMagMipLinear, TextureAddressMode.Clamp, TextureAddressMode.Clamp, TextureAddressMode.Clamp));
            _shadowTex = _device.CreateTexture2D(new Texture2DDescription {
                Width = ShadowMapSize, Height = ShadowMapSize, MipLevels = 1, ArraySize = 1,
                Format = Format.R32_Typeless, SampleDescription = new SampleDescription(1, 0),
                BindFlags = BindFlags.DepthStencil | BindFlags.ShaderResource
            });
            _shadowDsv = _device.CreateDepthStencilView(_shadowTex, new DepthStencilViewDescription(_shadowTex, DepthStencilViewDimension.Texture2D, Format.D32_Float, 0));
            _shadowSrv = _device.CreateShaderResourceView(_shadowTex, new ShaderResourceViewDescription(_shadowTex, ShaderResourceViewDimension.Texture2D, Format.R32_Float, 0, 1));
            _blendAlpha = _device.CreateBlendState(BlendDescription.NonPremultiplied);
            _dssNoWrite = _device.CreateDepthStencilState(new DepthStencilDescription(true, DepthWriteMask.Zero, ComparisonFunction.Less));
            _dssNoDepth = _device.CreateDepthStencilState(new DepthStencilDescription(false, DepthWriteMask.Zero, ComparisonFunction.Always));

            BuildClipmapMeshes();
            RebuildExcavatorMeshes();
            RebuildSupportMachineMeshes();
        }

        void BuildClipmapMeshes()
        {
            const int N = ClipmapLayout.RingCells, HoleIn = N / 4 + 2, HoleOut = 3 * N / 4 - 2;   // the hole is 2 cells smaller than the finer ring: they overlap, no cracks
            var rIdx = new List<uint>(N * N * 6);
            for (int y = 0; y < N; ++y)
                for (int x = 0; x < N; ++x)
                    if (x < HoleIn || x >= HoleOut || y < HoleIn || y >= HoleOut) AddCell(rIdx, N, x, y);
            _ringIndices = rIdx.Count;
            _ringVB = _device.CreateBuffer(GridVertices(N).AsSpan(), BindFlags.VertexBuffer);
            _ringIB = _device.CreateBuffer(rIdx.ToArray().AsSpan(), BindFlags.IndexBuffer);
            BuildCenterMesh();
        }

        void BuildCenterMesh()
        {
            _builtFineRadius = FineRadius;
            int n = ClipmapLayout.CenterCells(_builtFineRadius);
            var cIdx = new List<uint>(n * n * 6);
            for (int y = 0; y < n; ++y)
                for (int x = 0; x < n; ++x)
                    AddCell(cIdx, n, x, y);
            _centerIndices = cIdx.Count;
            _centerVB?.Dispose(); _centerIB?.Dispose();
            _centerVB = _device.CreateBuffer(GridVertices(n).AsSpan(), BindFlags.VertexBuffer);
            _centerIB = _device.CreateBuffer(cIdx.ToArray().AsSpan(), BindFlags.IndexBuffer);
        }

        static Vector2[] GridVertices(int n)
        {
            var verts = new Vector2[(n + 1) * (n + 1)];
            for (int y = 0; y <= n; ++y)
                for (int x = 0; x <= n; ++x)
                    verts[y * (n + 1) + x] = new Vector2(x - n / 2, y - n / 2);
            return verts;
        }

        static void AddCell(List<uint> idx, int n, int x, int y)
        {
            uint i00 = (uint)(y * (n + 1) + x);
            uint i10 = i00 + 1, i01 = i00 + (uint)(n + 1), i11 = i01 + 1;
            idx.Add(i00); idx.Add(i10); idx.Add(i11);
            idx.Add(i00); idx.Add(i11); idx.Add(i01);
        }

        void UploadHeightArray()
        {
            _heightSRV?.Dispose();
            _heightArray?.Dispose();
            _deltaSRV?.Dispose();
            _deltaArray?.Dispose();
            _deltaTouched.Clear();
            if (_store == null) return;
            var desc = new Texture2DDescription {
                Width = DgmTileStore.TileSize, Height = DgmTileStore.TileSize,
                MipLevels = 1, ArraySize = (uint)_store.Tiles.Length,
                Format = Format.R16_UNorm, SampleDescription = new SampleDescription(1, 0),
                BindFlags = BindFlags.ShaderResource, Usage = ResourceUsage.Default
            };
            _heightArray = _device.CreateTexture2D(desc);
            for (int i = 0; i < _store.Tiles.Length; ++i)
                _ctx.UpdateSubresource(_store.Tiles[i].AsSpan(), _heightArray, (uint)i, (uint)(DgmTileStore.TileSize * 2), 0);
            _heightSRV = _device.CreateShaderResourceView(_heightArray);
            desc.Format = Format.R16_SNorm;
            _deltaArray = _device.CreateTexture2D(desc);   // zero-initialised: no change
            _deltaSRV = _device.CreateShaderResourceView(_deltaArray);
            for (int i = 0; i < _store.Tiles.Length; ++i) UpdateDeltaSlice(i);
        }

        static void AddBox(List<VertexPNColor> v, List<uint> idx, Vector3 c, Vector3 s, Vector3 col)
        {
            Vector3 h = s * 0.5f;
            Vector3[] n = { Vector3.UnitX, -Vector3.UnitX, Vector3.UnitY, -Vector3.UnitY, Vector3.UnitZ, -Vector3.UnitZ };
            Vector3[][] f = {
                new[] { new Vector3(h.X,-h.Y,-h.Z), new Vector3(h.X,h.Y,-h.Z), new Vector3(h.X,h.Y,h.Z), new Vector3(h.X,-h.Y,h.Z) },
                new[] { new Vector3(-h.X,h.Y,-h.Z), new Vector3(-h.X,-h.Y,-h.Z), new Vector3(-h.X,-h.Y,h.Z), new Vector3(-h.X,h.Y,h.Z) },
                new[] { new Vector3(h.X,h.Y,-h.Z), new Vector3(-h.X,h.Y,-h.Z), new Vector3(-h.X,h.Y,h.Z), new Vector3(h.X,h.Y,h.Z) },
                new[] { new Vector3(-h.X,-h.Y,-h.Z), new Vector3(h.X,-h.Y,-h.Z), new Vector3(h.X,-h.Y,h.Z), new Vector3(-h.X,-h.Y,h.Z) },
                new[] { new Vector3(-h.X,-h.Y,h.Z), new Vector3(h.X,-h.Y,h.Z), new Vector3(h.X,h.Y,h.Z), new Vector3(-h.X,h.Y,h.Z) },
                new[] { new Vector3(-h.X,h.Y,-h.Z), new Vector3(h.X,h.Y,-h.Z), new Vector3(h.X,-h.Y,-h.Z), new Vector3(-h.X,-h.Y,-h.Z) },
            };
            for (int i = 0; i < 6; ++i) {
                uint b = (uint)v.Count;
                for (int k = 0; k < 4; ++k) v.Add(new VertexPNColor { Pos = c + f[i][k], Normal = n[i], Color = col });
                idx.Add(b); idx.Add(b + 1); idx.Add(b + 2);
                idx.Add(b); idx.Add(b + 2); idx.Add(b + 3);
            }
        }

        static void AddOctahedron(List<VertexPNColor> v, List<uint> idx, Vector3 c, Vector3 radii, Vector3 col)
        {
            Vector3[] pts = {
                c + new Vector3( radii.X, 0, 0), c + new Vector3(-radii.X, 0, 0),
                c + new Vector3(0,  radii.Y, 0), c + new Vector3(0, -radii.Y, 0),
                c + new Vector3(0, 0,  radii.Z), c + new Vector3(0, 0, -radii.Z),
            };
            int[,] faces = {
                { 0, 2, 4 }, { 2, 1, 4 }, { 1, 3, 4 }, { 3, 0, 4 },
                { 2, 0, 5 }, { 1, 2, 5 }, { 3, 1, 5 }, { 0, 3, 5 }
            };
            for (int f = 0; f < 8; ++f) {
                Vector3 a = pts[faces[f, 0]], b = pts[faces[f, 1]], p = pts[faces[f, 2]];
                Vector3 n = Vector3.Normalize(Vector3.Cross(b - a, p - a));
                uint bv = (uint)v.Count;
                v.Add(new VertexPNColor { Pos = a, Normal = n, Color = col });
                v.Add(new VertexPNColor { Pos = b, Normal = n, Color = col });
                v.Add(new VertexPNColor { Pos = p, Normal = n, Color = col });
                idx.Add(bv); idx.Add(bv + 1); idx.Add(bv + 2);
            }
        }

        static void AddRod(List<VertexPNColor> v, List<uint> idx, Vector3 a, Vector3 b, float w, Vector3 col)
        {
            Vector3 d = b - a;
            float len = d.Length();
            if (len < 1e-4f) return;
            Vector3 dir = d / len;
            Vector3 up = MathF.Abs(dir.Z) < 0.9f ? Vector3.UnitZ : Vector3.UnitX;
            Vector3 right = Vector3.Normalize(Vector3.Cross(up, dir));
            Vector3 nup = Vector3.Cross(dir, right);
            Vector3 mid = (a + b) * 0.5f;
            var m = new Matrix4x4(dir.X, dir.Y, dir.Z, 0, right.X, right.Y, right.Z, 0, nup.X, nup.Y, nup.Z, 0, mid.X, mid.Y, mid.Z, 1);
            var tv = new List<VertexPNColor>(); var ti = new List<uint>();
            AddBox(tv, ti, Vector3.Zero, new Vector3(len, w, w), col);
            uint baseV = (uint)v.Count;
            foreach (var vx in tv) v.Add(new VertexPNColor { Pos = Vector3.Transform(vx.Pos, m), Normal = Vector3.TransformNormal(vx.Normal, m), Color = col });
            foreach (var ix in ti) idx.Add(baseV + ix);
        }

        static void AddBeam(List<VertexPNColor> v, List<uint> idx, Vector3 a, Vector3 b, float widthY, float heightZ, Vector3 col)
        {
            Vector3 d = b - a;
            float len = d.Length();
            if (len < 1e-4f) return;
            Vector3 dir = d / len;
            Vector3 up = MathF.Abs(dir.Z) < 0.9f ? Vector3.UnitZ : Vector3.UnitX;
            Vector3 right = Vector3.Normalize(Vector3.Cross(up, dir));
            Vector3 nup = Vector3.Cross(dir, right);
            Vector3 mid = (a + b) * 0.5f;
            var m = new Matrix4x4(dir.X, dir.Y, dir.Z, 0, right.X, right.Y, right.Z, 0, nup.X, nup.Y, nup.Z, 0, mid.X, mid.Y, mid.Z, 1);
            var tv = new List<VertexPNColor>(); var ti = new List<uint>();
            AddBox(tv, ti, Vector3.Zero, new Vector3(len, widthY, heightZ), col);
            uint baseV = (uint)v.Count;
            foreach (var vx in tv) v.Add(new VertexPNColor { Pos = Vector3.Transform(vx.Pos, m), Normal = Vector3.TransformNormal(vx.Normal, m), Color = col });
            foreach (var ix in ti) idx.Add(baseV + ix);
        }

        static void AddCylinderPrism(List<VertexPNColor> v, List<uint> idx, Vector3 center, Vector3 axis, float radius, float length, int sides, Vector3 col)
        {
            float axLen = axis.Length();
            if (axLen < 1e-5f || radius <= 0f || length <= 0f || sides < 5) return;
            Vector3 ax = axis / axLen;
            Vector3 up = MathF.Abs(ax.Z) < 0.9f ? Vector3.UnitZ : Vector3.UnitX;
            Vector3 u = Vector3.Normalize(Vector3.Cross(up, ax));
            Vector3 w = Vector3.Cross(ax, u);
            Vector3 p0 = center - ax * (length * 0.5f);
            Vector3 p1 = center + ax * (length * 0.5f);

            for (int k = 0; k < sides; ++k) {
                float a0 = 2f * MathF.PI * k / sides;
                float a1 = 2f * MathF.PI * ((k + 1) % sides) / sides;
                Vector3 r0 = u * MathF.Cos(a0) + w * MathF.Sin(a0);
                Vector3 r1 = u * MathF.Cos(a1) + w * MathF.Sin(a1);
                Vector3 nMid = Vector3.Normalize(r0 + r1);
                uint b = (uint)v.Count;
                v.Add(new VertexPNColor { Pos = p0 + r0 * radius, Normal = nMid, Color = col });
                v.Add(new VertexPNColor { Pos = p0 + r1 * radius, Normal = nMid, Color = col });
                v.Add(new VertexPNColor { Pos = p1 + r1 * radius, Normal = nMid, Color = col });
                v.Add(new VertexPNColor { Pos = p1 + r0 * radius, Normal = nMid, Color = col });
                idx.Add(b); idx.Add(b + 1); idx.Add(b + 2);
                idx.Add(b); idx.Add(b + 2); idx.Add(b + 3);
            }
            // front (+ax) and back (-ax) end caps
            uint cBack = (uint)v.Count;
            v.Add(new VertexPNColor { Pos = p0, Normal = -ax, Color = col });
            for (int k = 0; k < sides; ++k) {
                float a0 = 2f * MathF.PI * k / sides;
                v.Add(new VertexPNColor { Pos = p0 + (u * MathF.Cos(a0) + w * MathF.Sin(a0)) * radius, Normal = -ax, Color = col });
            }
            for (int k = 0; k < sides; ++k) {
                idx.Add(cBack);
                idx.Add(cBack + 1 + (uint)((k + 1) % sides));
                idx.Add(cBack + 1 + (uint)k);
            }
            uint cFront = (uint)v.Count;
            v.Add(new VertexPNColor { Pos = p1, Normal = ax, Color = col });
            for (int k = 0; k < sides; ++k) {
                float a0 = 2f * MathF.PI * k / sides;
                v.Add(new VertexPNColor { Pos = p1 + (u * MathF.Cos(a0) + w * MathF.Sin(a0)) * radius, Normal = ax, Color = col });
            }
            for (int k = 0; k < sides; ++k) {
                idx.Add(cFront);
                idx.Add(cFront + 1 + (uint)k);
                idx.Add(cFront + 1 + (uint)((k + 1) % sides));
            }
        }

        static void AddTrussBeam(
            List<VertexPNColor> v, List<uint> idx,
            Vector3 p0, Vector3 p1, float halfW, float halfH, int bays,
            float chordThick, float braceThick, Vector3 chordCol, Vector3 braceCol)
        {
            Vector3 d = p1 - p0;
            float len = d.Length();
            if (len < 1e-3f) return;
            Vector3 dir = d / len;
            Vector3 up = MathF.Abs(dir.Z) < 0.9f ? Vector3.UnitZ : Vector3.UnitX;
            Vector3 right = Vector3.Normalize(Vector3.Cross(up, dir));
            Vector3 nup = Vector3.Cross(dir, right);

            Vector3 Corner(int b, float sy, float sz) =>
                p0 + dir * (len * b / bays) + right * (sy * halfW) + nup * (sz * halfH);

            // 4 continuous main chords
            AddRod(v, idx, Corner(0, -1, -1), Corner(bays, -1, -1), chordThick, chordCol);
            AddRod(v, idx, Corner(0, 1, -1), Corner(bays, 1, -1), chordThick, chordCol);
            AddRod(v, idx, Corner(0, -1, 1), Corner(bays, -1, 1), chordThick, chordCol);
            AddRod(v, idx, Corner(0, 1, 1), Corner(bays, 1, 1), chordThick, chordCol);

            for (int b = 0; b <= bays; ++b) {
                // vertical posts & top/bottom cross frames
                AddRod(v, idx, Corner(b, -1, -1), Corner(b, -1, 1), braceThick, braceCol);
                AddRod(v, idx, Corner(b, 1, -1), Corner(b, 1, 1), braceThick, braceCol);
                AddRod(v, idx, Corner(b, -1, 1), Corner(b, 1, 1), braceThick, braceCol);
                AddRod(v, idx, Corner(b, -1, -1), Corner(b, 1, -1), braceThick, braceCol);
                if (b < bays) {
                    bool flip = (b & 1) == 0;
                    AddRod(v, idx, Corner(b, -1, flip ? -1 : 1), Corner(b + 1, -1, flip ? 1 : -1), braceThick * 0.9f, braceCol);
                    AddRod(v, idx, Corner(b, 1, flip ? -1 : 1), Corner(b + 1, 1, flip ? 1 : -1), braceThick * 0.9f, braceCol);
                    AddRod(v, idx, Corner(b, -1, 1), Corner(b + 1, 1, 1), braceThick * 0.8f, braceCol);
                }
            }
        }

        void RebuildExcavatorMeshes()
        {
            _underVB?.Dispose(); _underIB?.Dispose();
            _superVB?.Dispose(); _superIB?.Dispose();
            _boomVB?.Dispose(); _boomIB?.Dispose();
            _wheelVB?.Dispose(); _wheelIB?.Dispose();

            var yellow = new Vector3(0.95f, 0.68f, 0.05f);
            var orange = new Vector3(0.92f, 0.42f, 0.08f);
            var dark = new Vector3(0.18f, 0.19f, 0.22f);
            var steel = new Vector3(0.58f, 0.61f, 0.65f);
            var lightSteel = new Vector3(0.76f, 0.79f, 0.83f);
            var glass = new Vector3(0.28f, 0.68f, 0.88f);
            var belt = new Vector3(0.10f, 0.11f, 0.13f);
            var concrete = new Vector3(0.45f, 0.46f, 0.48f);
            var e = _builtSpec;

            // 1. Undercarriage (12 crawlers in 3 bogie groups + 3-point equalizer triangle + slewing ring + cable drum)
            var uv = new List<VertexPNColor>(); var ui = new List<uint>();
            float trackW = MathF.Min(3.8f, (float)e.Width / 12f);
            foreach (float x in new[] { -15f, 0f, 15f }) {
                for (int k = 0; k < 4; ++k) {
                    float ty = -(float)e.Width / 2f + trackW / 2f + k * ((float)e.Width - trackW) / 3f;
                    AddBox(uv, ui, new Vector3(x, ty, 2.2f), new Vector3(16f, trackW, 3.6f), dark);
                    AddBox(uv, ui, new Vector3(x, ty, 2.2f), new Vector3(12f, trackW * 1.06f, 1.4f), steel);
                    AddCylinderPrism(uv, ui, new Vector3(x + 8.0f, ty, 2.2f), Vector3.UnitY, 2.0f, trackW * 0.96f, 12, dark);
                    AddCylinderPrism(uv, ui, new Vector3(x - 8.0f, ty, 2.2f), Vector3.UnitY, 2.0f, trackW * 0.96f, 12, dark);
                    AddBox(uv, ui, new Vector3(x, ty, 4.1f), new Vector3(18f, trackW * 0.95f, 0.5f), steel);
                    AddBox(uv, ui, new Vector3(x, ty, 0.4f), new Vector3(18f, trackW * 0.95f, 0.5f), steel);
                }
                AddBeam(uv, ui, new Vector3(x, -(float)e.Width * 0.48f, 5.2f), new Vector3(x, (float)e.Width * 0.48f, 5.2f), 5.5f, 2.0f, steel);
            }
            AddBeam(uv, ui, new Vector3(-15, 0, 6.8f), new Vector3(15, 0, 6.8f), 12f, 2.4f, steel);
            AddRod(uv, ui, new Vector3(-15, -14, 6.2f), new Vector3(15, 0, 6.8f), 3.0f, yellow);
            AddRod(uv, ui, new Vector3(-15, 14, 6.2f), new Vector3(15, 0, 6.8f), 3.0f, yellow);
            AddCylinderPrism(uv, ui, new Vector3(0, 0, 9.2f), Vector3.UnitZ, 12.0f, 2.8f, 20, dark);
            AddCylinderPrism(uv, ui, new Vector3(0, 0, 10.6f), Vector3.UnitZ, 10.8f, 1.0f, 20, orange);
            // High-voltage trailing cable reel drum on rear bogie
            AddCylinderPrism(uv, ui, new Vector3(-22, 11, 5.0f), Vector3.UnitY, 2.8f, 4.2f, 14, orange);
            _underIdx = ui.Count;
            _underVB = _device.CreateBuffer(uv.ToArray().AsSpan(), BindFlags.VertexBuffer);
            _underIB = _device.CreateBuffer(ui.ToArray().AsSpan(), BindFlags.IndexBuffer);

            // 2. Superstructure: machinery deck, louvered houses, glazed cab, lattice A-frame tower, lattice counterweight truss + ballast slabs
            var sv = new List<VertexPNColor>(); var si = new List<uint>();
            AddBox(sv, si, new Vector3(-6, 0, 11.8f), new Vector3(48, 30, 2.2f), steel);
            // Perimeter deck safety railings
            AddRod(sv, si, new Vector3(-29, 14.5f, 14.2f), new Vector3(17, 14.5f, 14.2f), 0.35f, yellow);
            AddRod(sv, si, new Vector3(-29, -14.5f, 14.2f), new Vector3(17, -14.5f, 14.2f), 0.35f, yellow);
            // Main machinery house + dark cooling louvers + exhaust stacks + upper switchgear room
            AddBox(sv, si, new Vector3(-4, 0, 17.5f), new Vector3(38, 24, 9.5f), yellow);
            AddBox(sv, si, new Vector3(-4, 12.1f, 18.0f), new Vector3(26, 0.6f, 5.0f), dark);
            AddBox(sv, si, new Vector3(-4, -12.1f, 18.0f), new Vector3(26, 0.6f, 5.0f), dark);
            AddBox(sv, si, new Vector3(-24, 0, 19.0f), new Vector3(12, 18, 10), dark);
            AddBox(sv, si, new Vector3(2, 0, 23.8f), new Vector3(22, 16, 4.5f), lightSteel);
            // Forward glazed operator cab + stair access
            AddBox(sv, si, new Vector3(14, 7.5f, 24.5f), new Vector3(9, 7, 6.2f), yellow);
            AddBox(sv, si, new Vector3(18.6f, 7.5f, 25.0f), new Vector3(0.4f, 5.8f, 3.6f), glass);
            AddBox(sv, si, new Vector3(14, 11.1f, 25.0f), new Vector3(6.5f, 0.4f, 3.6f), glass);
            // Central discharge hopper drum receiving boom belt material for articulated loading bridge
            AddCylinderPrism(sv, si, new Vector3(0, 0, 13.5f), Vector3.UnitZ, 4.2f, 5.0f, 14, dark);

            // True 3D 4-chord cross-braced lattice A-frame main pylon
            float towerH = (float)e.Height;
            var pBaseL = new Vector3(-8, 9.2f, 22f);
            var pBaseR = new Vector3(-8, -9.2f, 22f);
            var topL = new Vector3(-4, 5.0f, towerH);
            var topR = new Vector3(-4, -5.0f, towerH);
            AddTrussBeam(sv, si, pBaseL, topL, 2.2f, 2.2f, 6, 1.0f, 0.55f, lightSteel, steel);
            AddTrussBeam(sv, si, pBaseR, topR, 2.2f, 2.2f, 6, 1.0f, 0.55f, lightSteel, steel);
            AddTrussBeam(sv, si, topL + new Vector3(0, 1.5f, 0), topR + new Vector3(0, -1.5f, 0), 1.8f, 1.8f, 3, 0.95f, 0.5f, orange, lightSteel);
            AddTrussBeam(sv, si, Vector3.Lerp(pBaseL, topL, 0.52f), Vector3.Lerp(pBaseR, topR, 0.52f), 1.4f, 1.4f, 3, 0.8f, 0.45f, lightSteel, steel);
            AddCylinderPrism(sv, si, topL + new Vector3(1.0f, 0, 1.2f), Vector3.UnitY, 2.2f, 1.6f, 14, orange);
            AddCylinderPrism(sv, si, topR + new Vector3(1.0f, 0, 1.2f), Vector3.UnitY, 2.2f, 1.6f, 14, orange);

            // Lattice counterweight boom + stacked concrete ballast slabs + multi-strand tension guys
            var cwL = new Vector3(-60, 5.8f, 33f);
            var cwR = new Vector3(-60, -5.8f, 33f);
            AddTrussBeam(sv, si, new Vector3(-12, 5.8f, 25f), cwL, 1.6f, 2.0f, 6, 0.9f, 0.45f, yellow, steel);
            AddTrussBeam(sv, si, new Vector3(-12, -5.8f, 25f), cwR, 1.6f, 2.0f, 6, 0.9f, 0.45f, yellow, steel);
            AddTrussBeam(sv, si, cwL, cwR, 1.5f, 1.5f, 3, 0.85f, 0.45f, dark, steel);
            AddBox(sv, si, new Vector3(-58, 0, 31.5f), new Vector3(24, 15, 11), dark);
            for (int k = 0; k < 4; ++k)
                AddBox(sv, si, new Vector3(-52 - k * 4.5f, 0, 38.2f), new Vector3(3.5f, 13.5f, 2.2f), concrete);
            AddBox(sv, si, new Vector3(-70.2f, 0, 31.5f), new Vector3(0.6f, 14.5f, 3.0f), orange);
            // Multi-strand guy stays from A-frame tower sheaves to counterweight & rear struts
            AddRod(sv, si, topL, cwL + new Vector3(0, 0, 3f), 0.7f, steel);
            AddRod(sv, si, topR, cwR + new Vector3(0, 0, 3f), 0.7f, steel);
            AddRod(sv, si, topL, new Vector3(-42, 5.8f, 31f), 0.55f, lightSteel);
            AddRod(sv, si, topR, new Vector3(-42, -5.8f, 31f), 0.55f, lightSteel);

            // Boom pivot trunnion housings at (4, +/-4, 30)
            AddCylinderPrism(sv, si, new Vector3(4, 0, 30), Vector3.UnitY, 2.0f, 9.5f, 12, orange);
            _superIdx = si.Count;
            _superVB = _device.CreateBuffer(sv.ToArray().AsSpan(), BindFlags.VertexBuffer);
            _superIB = _device.CreateBuffer(si.ToArray().AsSpan(), BindFlags.IndexBuffer);

            // 3. Bucket-Wheel Lattice Boom: 4-chord 3D steel truss + troughed belt + walkways + hoist guys + wheel drive gearbox + front cab + Austragsschurre
            var bv = new List<VertexPNColor>(); var bi = new List<uint>();
            float hubZ = (float)e.Wheel / 2f + 1f;
            var relHub = new Vector3((float)e.Reach - 4f, 0, hubZ - 30f);
            Vector3 boomDir = Vector3.Normalize(relHub);
            Vector3 spreaderTop = relHub * 0.76f + new Vector3(0, 0, 8.0f);
            AddTrussBeam(bv, bi, Vector3.Zero, relHub - boomDir * 3.5f, 3.3f, 3.2f, 10, 0.95f, 0.50f, yellow, lightSteel);
            // Troughed conveyor belt + side walkway safety rails + periodic idler frames
            AddBeam(bv, bi, new Vector3(1.5f, 0, -0.4f), relHub - boomDir * 2.0f + new Vector3(0, 0, -0.4f), 3.0f, 0.65f, belt);
            AddRod(bv, bi, new Vector3(2, 4.1f, -0.5f), relHub + new Vector3(-4, 4.1f, -0.5f), 0.35f, orange);
            AddRod(bv, bi, new Vector3(2, -4.1f, -0.5f), relHub + new Vector3(-4, -4.1f, -0.5f), 0.35f, orange);
            // Boom suspension A-frame spreader bar (dynamic hoist cables drawn live in RenderScene between boom & tower sheaves)
            AddRod(bv, bi, relHub * 0.72f + new Vector3(0, 3.3f, 3.2f), spreaderTop + new Vector3(0, 3.0f, 0), 0.8f, orange);
            AddRod(bv, bi, relHub * 0.72f + new Vector3(0, -3.3f, 3.2f), spreaderTop + new Vector3(0, -3.0f, 0), 0.8f, orange);
            AddRod(bv, bi, spreaderTop + new Vector3(0, 3.0f, 0), spreaderTop + new Vector3(0, -3.0f, 0), 0.8f, orange);
            // Boom-tip cantilevered operator cabin (glass windows) + heavy planetary gearbox housing + Austragsschurre ring chute
            AddBox(bv, bi, relHub + new Vector3(-11f, 5.4f, 2.2f), new Vector3(6.5f, 4.2f, 4.2f), yellow);
            AddBox(bv, bi, relHub + new Vector3(-7.7f, 5.4f, 2.5f), new Vector3(0.4f, 3.4f, 2.6f), glass);
            AddCylinderPrism(bv, bi, relHub + new Vector3(0, -4.2f, 0), Vector3.UnitY, 2.8f, 4.5f, 12, dark);
            AddBox(bv, bi, relHub + new Vector3(-1.5f, -5.8f, 0), new Vector3(7.0f, 3.0f, 3.2f), orange);
            AddBox(bv, bi, relHub + new Vector3(-3.5f, 0.8f, 0.5f), new Vector3(4.5f, 4.2f, 6.0f), dark); // Austragsschurre
            _boomIdx = bi.Count;
            _boomVB = _device.CreateBuffer(bv.ToArray().AsSpan(), BindFlags.VertexBuffer);
            _boomIB = _device.CreateBuffer(bi.ToArray().AsSpan(), BindFlags.IndexBuffer);

            // 4. Bucket Wheel: central shaft, outer/inner 24-segment circular steel rings, dual spokes, 3-part scoop buckets with cutting teeth
            var wv = new List<VertexPNColor>(); var wi = new List<uint>();
            float R = (float)e.Wheel / 2f;
            AddCylinderPrism(wv, wi, Vector3.Zero, Vector3.UnitY, 2.4f, 6.2f, 16, orange);
            AddCylinderPrism(wv, wi, Vector3.Zero, Vector3.UnitY, 3.4f, 2.2f, 16, dark);
            const int ringSegs = 24;
            for (int k = 0; k < ringSegs; ++k) {
                float a0 = (float)k / ringSegs * MathF.PI * 2f;
                float a1 = (float)(k + 1) / ringSegs * MathF.PI * 2f;
                Vector3 o0 = new Vector3(MathF.Cos(a0) * (R - 1.1f), 0, MathF.Sin(a0) * (R - 1.1f));
                Vector3 o1 = new Vector3(MathF.Cos(a1) * (R - 1.1f), 0, MathF.Sin(a1) * (R - 1.1f));
                AddRod(wv, wi, o0 + new Vector3(0, 1.3f, 0), o1 + new Vector3(0, 1.3f, 0), 0.75f, orange);
                AddRod(wv, wi, o0 + new Vector3(0, -1.3f, 0), o1 + new Vector3(0, -1.3f, 0), 0.75f, orange);
                Vector3 i0 = new Vector3(MathF.Cos(a0) * (R * 0.55f), 0, MathF.Sin(a0) * (R * 0.55f));
                Vector3 i1 = new Vector3(MathF.Cos(a1) * (R * 0.55f), 0, MathF.Sin(a1) * (R * 0.55f));
                AddRod(wv, wi, i0, i1, 0.55f, lightSteel);
            }
            for (int i = 0; i < e.Buckets; ++i) {
                float a = (float)i / e.Buckets * MathF.PI * 2f;
                float at = a + 0.14f;
                Vector3 rad = new Vector3(MathF.Cos(a), 0, MathF.Sin(a));
                Vector3 tan = new Vector3(-MathF.Sin(a), 0, MathF.Cos(a));
                // Twin radial spokes
                AddRod(wv, wi, new Vector3(0, 1.3f, 0), rad * (R - 1.0f) + new Vector3(0, 1.3f, 0), 0.55f, steel);
                AddRod(wv, wi, new Vector3(0, -1.3f, 0), rad * (R - 1.0f) + new Vector3(0, -1.3f, 0), 0.55f, steel);
                // 3-part scoop bucket: back scoop, cheeks, hardened dark cutting lip
                Vector3 bPos = rad * R;
                AddBeam(wv, wi, bPos - tan * 1.4f, bPos + tan * 1.4f, 3.2f, 2.2f, yellow);
                AddBeam(wv, wi, bPos + tan * 1.1f + rad * 0.6f, bPos + tan * 1.9f + rad * 0.3f, 3.4f, 0.9f, dark);
            }
            _wheelIdx = wi.Count;
            _wheelVB = _device.CreateBuffer(wv.ToArray().AsSpan(), BindFlags.VertexBuffer);
            _wheelIB = _device.CreateBuffer(wi.ToArray().AsSpan(), BindFlags.IndexBuffer);
        }

        void RebuildSupportMachineMeshes()
        {
            _spUnderVB?.Dispose(); _spUnderIB?.Dispose();
            _spSuperVB?.Dispose(); _spSuperIB?.Dispose();
            _spBoomVB?.Dispose(); _spBoomIB?.Dispose();
            _bswVB?.Dispose(); _bswIB?.Dispose();
            _hopperVB?.Dispose(); _hopperIB?.Dispose();
            _bridgeVB?.Dispose(); _bridgeIB?.Dispose();
            _cableVB?.Dispose(); _cableIB?.Dispose();
            _bvVB?.Dispose(); _bvIB?.Dispose();

            var yellow = new Vector3(0.95f, 0.68f, 0.05f);
            var orange = new Vector3(0.92f, 0.42f, 0.08f);
            var sky = new Vector3(0.18f, 0.65f, 0.90f);
            var dark = new Vector3(0.18f, 0.19f, 0.22f);
            var steel = new Vector3(0.58f, 0.61f, 0.65f);
            var lightSteel = new Vector3(0.76f, 0.79f, 0.83f);
            var glass = new Vector3(0.28f, 0.68f, 0.88f);
            var belt = new Vector3(0.10f, 0.11f, 0.13f);
            var concrete = new Vector3(0.45f, 0.46f, 0.48f);

            var s = _spreaderSpec ?? SpreaderModelSpec.Default;
            float spLen = MathF.Max(20f, s.BoomLengthM);
            float cwLen = MathF.Max(16f, s.CounterweightBoomLengthM);
            float towerH = MathF.Max(30f, s.TowerHeightM);
            float halfGauge = MathF.Max(8f, s.TrackGaugeM * 0.5f);

            // 1. Spreader Undercarriage (3 crawler bogie groups = 6 wide tracks, 3-point equalizer frame, slewing gear ring, cable reel)
            var suv = new List<VertexPNColor>(); var sui = new List<uint>();
            foreach (float x in new[] { -12f, 0f, 12f }) {
                foreach (float ty in new[] { -halfGauge, halfGauge }) {
                    AddBox(suv, sui, new Vector3(x, ty, 2.0f), new Vector3(13.5f, 3.6f, 3.2f), dark);
                    AddBox(suv, sui, new Vector3(x, ty, 2.0f), new Vector3(10.5f, 3.8f, 1.2f), steel);
                    AddCylinderPrism(suv, sui, new Vector3(x + 6.8f, ty, 2.0f), Vector3.UnitY, 1.75f, 3.5f, 12, dark);
                    AddCylinderPrism(suv, sui, new Vector3(x - 6.8f, ty, 2.0f), Vector3.UnitY, 1.75f, 3.5f, 12, dark);
                    AddBox(suv, sui, new Vector3(x, ty, 3.8f), new Vector3(14.8f, 3.4f, 0.45f), steel);
                    AddBox(suv, sui, new Vector3(x, ty, 0.35f), new Vector3(14.8f, 3.4f, 0.45f), steel);
                }
                AddBeam(suv, sui, new Vector3(x, -(halfGauge + 1.5f), 4.7f), new Vector3(x, halfGauge + 1.5f, 4.7f), 4.4f, 1.8f, steel);
            }
            AddBeam(suv, sui, new Vector3(-12f, 0f, 6.0f), new Vector3(12f, 0f, 6.0f), 10.5f, 2.2f, steel);
            AddRod(suv, sui, new Vector3(-12f, -halfGauge * 0.85f, 5.4f), new Vector3(12f, 0f, 6.0f), 2.4f, yellow);
            AddRod(suv, sui, new Vector3(-12f, halfGauge * 0.85f, 5.4f), new Vector3(12f, 0f, 6.0f), 2.4f, yellow);
            AddCylinderPrism(suv, sui, new Vector3(0, 0, 8.2f), Vector3.UnitZ, 9.8f, 2.5f, 20, dark);
            AddCylinderPrism(suv, sui, new Vector3(0, 0, 9.5f), Vector3.UnitZ, 8.8f, 0.9f, 20, orange);
            AddCylinderPrism(suv, sui, new Vector3(-17f, halfGauge * 0.55f, 4.6f), Vector3.UnitY, 2.2f, 3.2f, 14, orange); // HV trailing cable reel
            _spUnderIdx = sui.Count;
            _spUnderVB = _device.CreateBuffer(suv.ToArray().AsSpan(), BindFlags.VertexBuffer);
            _spUnderIB = _device.CreateBuffer(sui.ToArray().AsSpan(), BindFlags.IndexBuffer);

            // 2. Spreader Superstructure (machinery deck + handrails, louvered house, glazed cab, lattice A-frame tower, counterweight truss + ballast slabs)
            var ssv = new List<VertexPNColor>(); var ssi = new List<uint>();
            AddBox(ssv, ssi, new Vector3(-2, 0, 10.8f), new Vector3(34, 23, 2.1f), steel);
            AddRod(ssv, ssi, new Vector3(-18.5f, 11.2f, 13.0f), new Vector3(14.5f, 11.2f, 13.0f), 0.30f, yellow);
            AddRod(ssv, ssi, new Vector3(-18.5f, -11.2f, 13.0f), new Vector3(14.5f, -11.2f, 13.0f), 0.30f, yellow);
            AddBox(ssv, ssi, new Vector3(-1, 0, 15.2f), new Vector3(25, 16.5f, 7.8f), yellow);
            AddBox(ssv, ssi, new Vector3(-1, 8.4f, 15.5f), new Vector3(17, 0.5f, 4.2f), dark);
            AddBox(ssv, ssi, new Vector3(-1, -8.4f, 15.5f), new Vector3(17, 0.5f, 4.2f), dark);
            AddBox(ssv, ssi, new Vector3(1.5f, 0, 20.6f), new Vector3(15, 12, 3.4f), lightSteel);
            // Glazed forward operator cab
            AddBox(ssv, ssi, new Vector3(10.5f, 5.8f, 20.8f), new Vector3(7.8f, 6.2f, 5.2f), yellow);
            AddBox(ssv, ssi, new Vector3(14.5f, 5.8f, 21.3f), new Vector3(0.4f, 5.0f, 3.2f), glass);
            AddBox(ssv, ssi, new Vector3(10.5f, 9.0f, 21.3f), new Vector3(5.6f, 0.4f, 3.2f), glass);
            // Central receiving transfer chute drum
            AddCylinderPrism(ssv, ssi, new Vector3(0, 0, 12.6f), Vector3.UnitZ, 3.8f, 4.8f, 16, dark);
            // 4-chord lattice A-frame pylon with mid cross-truss and top sheave drums
            var spBaseL = new Vector3(-3, 7.8f, 19f);
            var spBaseR = new Vector3(-3, -7.8f, 19f);
            var spTopL = new Vector3(-1, 4.2f, towerH);
            var spTopR = new Vector3(-1, -4.2f, towerH);
            AddTrussBeam(ssv, ssi, spBaseL, spTopL, 1.9f, 1.9f, 6, 0.85f, 0.45f, lightSteel, steel);
            AddTrussBeam(ssv, ssi, spBaseR, spTopR, 1.9f, 1.9f, 6, 0.85f, 0.45f, lightSteel, steel);
            AddTrussBeam(ssv, ssi, Vector3.Lerp(spBaseL, spTopL, 0.50f), Vector3.Lerp(spBaseR, spTopR, 0.50f), 1.3f, 1.3f, 3, 0.7f, 0.4f, lightSteel, steel);
            AddTrussBeam(ssv, ssi, spTopL + new Vector3(0, 1.3f, 0), spTopR + new Vector3(0, -1.3f, 0), 1.5f, 1.5f, 3, 0.8f, 0.45f, orange, lightSteel);
            AddCylinderPrism(ssv, ssi, spTopL + new Vector3(0.8f, 0, 1.0f), Vector3.UnitY, 1.8f, 1.4f, 14, orange);
            AddCylinderPrism(ssv, ssi, spTopR + new Vector3(0.8f, 0, 1.0f), Vector3.UnitY, 1.8f, 1.4f, 14, orange);
            // Counterweight lattice boom + stacked concrete ballast slabs + multi-strand guys
            var scwL = new Vector3(-cwLen, 4.8f, 22f);
            var scwR = new Vector3(-cwLen, -4.8f, 22f);
            AddTrussBeam(ssv, ssi, new Vector3(-8, 4.8f, 17.5f), scwL, 1.35f, 1.6f, 5, 0.78f, 0.42f, yellow, steel);
            AddTrussBeam(ssv, ssi, new Vector3(-8, -4.8f, 17.5f), scwR, 1.35f, 1.6f, 5, 0.78f, 0.42f, yellow, steel);
            AddTrussBeam(ssv, ssi, scwL, scwR, 1.2f, 1.2f, 2, 0.7f, 0.38f, dark, steel);
            AddBox(ssv, ssi, new Vector3(-(cwLen - 1f), 0, 21.0f), new Vector3(16, 12.5f, 9.0f), dark);
            for (int k = 0; k < 4; ++k)
                AddBox(ssv, ssi, new Vector3(-(cwLen - 6f) - k * 3.4f, 0, 26.6f), new Vector3(2.8f, 11.4f, 2.0f), concrete);
            AddBox(ssv, ssi, new Vector3(-(cwLen + 7.2f), 0, 21.0f), new Vector3(0.5f, 12.0f, 2.4f), orange);
            AddRod(ssv, ssi, spTopL, scwL + new Vector3(0, 0, 2.4f), 0.65f, steel);
            AddRod(ssv, ssi, spTopR, scwR + new Vector3(0, 0, 2.4f), 0.65f, steel);
            AddRod(ssv, ssi, spTopL, new Vector3(-cwLen * 0.68f, 4.8f, 20.5f), 0.48f, lightSteel);
            AddRod(ssv, ssi, spTopR, new Vector3(-cwLen * 0.68f, -4.8f, 20.5f), 0.48f, lightSteel);
            // Boom pivot trunnion housing
            AddCylinderPrism(ssv, ssi, new Vector3(s.BoomPivotX, 0, s.BoomPivotZ), Vector3.UnitY, 1.6f, 8.2f, 14, orange);
            _spSuperIdx = ssi.Count;
            _spSuperVB = _device.CreateBuffer(ssv.ToArray().AsSpan(), BindFlags.VertexBuffer);
            _spSuperIB = _device.CreateBuffer(ssi.ToArray().AsSpan(), BindFlags.IndexBuffer);

            // 3. Spreader Parametric Lattice Discharge Boom (pivoted at (BoomPivotX, 0, BoomPivotZ))
            var sbv = new List<VertexPNColor>(); var sbi = new List<uint>();
            int innerBays = Math.Max(4, s.BoomTrussBays / 2);
            int outerBays = Math.Max(4, s.BoomTrussBays - innerBays);
            float midX = spLen * 0.55f;
            AddTrussBeam(sbv, sbi, Vector3.Zero, new Vector3(midX, 0, 0), 2.7f, 2.6f, innerBays, 0.82f, 0.44f, yellow, lightSteel);
            AddTrussBeam(sbv, sbi, new Vector3(midX, 0, 0), new Vector3(spLen, 0, 0), 2.1f, 2.0f, outerBays, 0.68f, 0.36f, yellow, lightSteel);
            // Troughed discharge belt + periodic idler frames + side walkways & handrails
            AddBeam(sbv, sbi, new Vector3(0, 0, -0.35f), new Vector3(spLen - 1.2f, 0, -0.35f), 2.5f, 0.55f, belt);
            for (float ix = 6f; ix < spLen - 4f; ix += 8f)
                AddBeam(sbv, sbi, new Vector3(ix, -1.6f, -0.8f), new Vector3(ix, 1.6f, -0.8f), 0.45f, 0.45f, dark);
            AddRod(sbv, sbi, new Vector3(2, 3.3f, 0.2f), new Vector3(spLen - 2, 2.6f, 0.2f), 0.28f, orange);
            AddRod(sbv, sbi, new Vector3(2, -3.3f, 0.2f), new Vector3(spLen - 2, -2.6f, 0.2f), 0.28f, orange);
            // Mid-boom suspension spreader bar (for live guy cables from tower sheaves)
            AddRod(sbv, sbi, new Vector3(midX, 2.5f, 2.5f), new Vector3(midX, 2.5f, 6.2f), 0.65f, orange);
            AddRod(sbv, sbi, new Vector3(midX, -2.5f, 2.5f), new Vector3(midX, -2.5f, 6.2f), 0.65f, orange);
            AddRod(sbv, sbi, new Vector3(midX, 2.5f, 6.2f), new Vector3(midX, -2.5f, 6.2f), 0.65f, orange);
            // Discharge head pulley, drive housing & curved dust discharge hood/skirt
            AddCylinderPrism(sbv, sbi, new Vector3(spLen, 0, -0.2f), Vector3.UnitY, s.DischargePulleyRadiusM, 3.4f, 14, orange);
            AddBox(sbv, sbi, new Vector3(spLen - 2.0f, -2.4f, -0.2f), new Vector3(3.2f, 1.8f, 2.2f), dark);
            AddBox(sbv, sbi, new Vector3(spLen + 1.1f, 0, -2.8f), new Vector3(3.8f, 3.4f, 5.4f), orange);
            AddBox(sbv, sbi, new Vector3(spLen + 1.1f, 0, -6.2f), new Vector3(3.2f, 2.8f, 2.0f), dark);
            _spBoomIdx = sbi.Count;
            _spBoomVB = _device.CreateBuffer(sbv.ToArray().AsSpan(), BindFlags.VertexBuffer);
            _spBoomIB = _device.CreateBuffer(sbi.ToArray().AsSpan(), BindFlags.IndexBuffer);

            // 4. Bandschleifenwagen (BSW / bandwagon with signature S-belt-loop ramp lifting Kippstrossenband to feeder chute)
            var bswv = new List<VertexPNColor>(); var bswi = new List<uint>();
            float bswHalf = s.BswRampLengthM * 0.5f;
            foreach (float cx in new[] { -6.5f, 6.5f })
                foreach (float cy in new[] { -4.4f, 4.4f }) {
                    AddBox(bswv, bswi, new Vector3(cx, cy, 1.45f), new Vector3(7.0f, 2.3f, 2.3f), dark);
                    AddCylinderPrism(bswv, bswi, new Vector3(cx + 3.5f, cy, 1.45f), Vector3.UnitY, 1.15f, 2.2f, 10, dark);
                    AddCylinderPrism(bswv, bswi, new Vector3(cx - 3.5f, cy, 1.45f), Vector3.UnitY, 1.15f, 2.2f, 10, dark);
                    AddBox(bswv, bswi, new Vector3(cx, cy, 2.7f), new Vector3(7.6f, 2.1f, 0.35f), steel);
                }
            AddBox(bswv, bswi, new Vector3(0, 0, 3.8f), new Vector3(17.5f, 11.0f, 1.8f), steel);
            // Elevating lattice truss + upper carry belt + lower return-loop belt + twin deflection pulleys
            Vector3 rampStart = new Vector3(-bswHalf, 0, 3.4f);
            Vector3 rampTop = new Vector3(bswHalf, 0, 11.8f);
            AddTrussBeam(bswv, bswi, rampStart, rampTop, 2.1f, 1.85f, 5, 0.6f, 0.35f, sky, lightSteel);
            AddBeam(bswv, bswi, rampStart + new Vector3(0, 0, 0.2f), rampTop + new Vector3(0, 0, 0.2f), 2.5f, 0.45f, belt);
            AddBeam(bswv, bswi, rampTop + new Vector3(-1.5f, 0, -2.8f), new Vector3(-bswHalf + 3f, 0, 3.4f), 2.3f, 0.35f, belt); // return loop
            AddCylinderPrism(bswv, bswi, rampTop + new Vector3(0.4f, 0, -0.3f), Vector3.UnitY, 1.1f, 2.8f, 12, orange);          // upper head pulley
            AddCylinderPrism(bswv, bswi, rampTop + new Vector3(-1.8f, 0, -3.0f), Vector3.UnitY, 0.95f, 2.8f, 12, orange);         // lower loop bend pulley
            AddBox(bswv, bswi, new Vector3(bswHalf - 0.5f, 0, 8.5f), new Vector3(4.8f, 4.8f, 5.4f), yellow);
            AddBox(bswv, bswi, new Vector3(3.0f, 6.2f, 6.4f), new Vector3(4.4f, 3.4f, 3.4f), yellow);
            AddBox(bswv, bswi, new Vector3(5.3f, 6.2f, 6.6f), new Vector3(0.35f, 2.6f, 2.1f), glass);
            _bswIdx = bswi.Count;
            _bswVB = _device.CreateBuffer(bswv.ToArray().AsSpan(), BindFlags.VertexBuffer);
            _bswIB = _device.CreateBuffer(bswi.ToArray().AsSpan(), BindFlags.IndexBuffer);

            // 5. Trichterwagen (mobile rail-mounted hopper car riding on fixed Strossenband)
            var hv = new List<VertexPNColor>(); var hi = new List<uint>();
            foreach (float cx in new[] { -5.5f, 5.5f })
                foreach (float cy in new[] { -4.4f, 4.4f }) {
                    AddBox(hv, hi, new Vector3(cx, cy, 1.4f), new Vector3(6.2f, 2.2f, 2.2f), dark);
                    AddCylinderPrism(hv, hi, new Vector3(cx + 3.0f, cy, 1.4f), Vector3.UnitY, 1.1f, 2.1f, 10, dark);
                    AddCylinderPrism(hv, hi, new Vector3(cx - 3.0f, cy, 1.4f), Vector3.UnitY, 1.1f, 2.1f, 10, dark);
                }
            AddBox(hv, hi, new Vector3(0, 0, 4.0f), new Vector3(15, 10.5f, 1.8f), steel);
            // Wide flared trapezoidal steel receiving hopper (4 angled walls + dark throat)
            AddBeam(hv, hi, new Vector3(-5.0f, 0, 7.6f), new Vector3(5.0f, 0, 7.6f), 11.5f, 4.2f, orange);
            AddBeam(hv, hi, new Vector3(-3.8f, 0, 8.4f), new Vector3(3.8f, 0, 8.4f), 8.2f, 3.2f, dark);
            AddBox(hv, hi, new Vector3(0, 5.8f, 6.6f), new Vector3(4.5f, 3.2f, 3.4f), sky);
            AddBox(hv, hi, new Vector3(0, 7.5f, 6.8f), new Vector3(3.2f, 0.35f, 2.0f), glass);
            _hopperIdx = hi.Count;
            _hopperVB = _device.CreateBuffer(hv.ToArray().AsSpan(), BindFlags.VertexBuffer);
            _hopperIB = _device.CreateBuffer(hi.ToArray().AsSpan(), BindFlags.IndexBuffer);

            // 6. Articulated Connecting Lattice Bridge (unit length X=0..1, scaled by distance in RenderScene)
            var brv = new List<VertexPNColor>(); var bri = new List<uint>();
            AddTrussBeam(brv, bri, new Vector3(0, 0, 0), new Vector3(1, 0, 0), 2.1f, 1.9f, 4, 0.03f, 0.018f, yellow, lightSteel);
            // Because X gets stretched by len (30..100m), keep cross bracing rods thick enough laterally via steel chord beams along +X
            AddBox(brv, bri, new Vector3(0.5f, 2.0f, 1.8f), new Vector3(1.0f, 0.45f, 0.45f), yellow);
            AddBox(brv, bri, new Vector3(0.5f, -2.0f, 1.8f), new Vector3(1.0f, 0.45f, 0.45f), yellow);
            AddBox(brv, bri, new Vector3(0.5f, 2.0f, -1.6f), new Vector3(1.0f, 0.45f, 0.45f), steel);
            AddBox(brv, bri, new Vector3(0.5f, -2.0f, -1.6f), new Vector3(1.0f, 0.45f, 0.45f), steel);
            AddBox(brv, bri, new Vector3(0.5f, 0f, -0.3f), new Vector3(1.0f, 2.6f, 0.5f), belt);
            _bridgeIdx = bri.Count;
            _bridgeVB = _device.CreateBuffer(brv.ToArray().AsSpan(), BindFlags.VertexBuffer);
            _bridgeIB = _device.CreateBuffer(bri.ToArray().AsSpan(), BindFlags.IndexBuffer);

            // 7. Unit-length Steel Hoist/Guy Cable (X=0..1, cross-section 0.55x0.55 m)
            var cv = new List<VertexPNColor>(); var ci = new List<uint>();
            AddBox(cv, ci, new Vector3(0.5f, 0f, 0f), new Vector3(1.0f, 0.55f, 0.55f), lightSteel);
            _cableIdx = ci.Count;
            _cableVB = _device.CreateBuffer(cv.ToArray().AsSpan(), BindFlags.VertexBuffer);
            _cableIB = _device.CreateBuffer(ci.ToArray().AsSpan(), BindFlags.IndexBuffer);

            // 8. Detailed Industrial Bandverteiler Transfer Station
            var bvv = new List<VertexPNColor>(); var bvi = new List<uint>();
            AddBox(bvv, bvi, new Vector3(0, 0, 1.2f), new Vector3(24, 24, 2.4f), concrete);
            foreach (float cx in new[] { -8.5f, 8.5f })
                foreach (float cy in new[] { -8.5f, 8.5f })
                    AddBox(bvv, bvi, new Vector3(cx, cy, 8f), new Vector3(1.6f, 1.6f, 12f), steel);
            AddBox(bvv, bvi, new Vector3(0, 0, 13.5f), new Vector3(20, 20, 1.5f), steel);
            AddBox(bvv, bvi, new Vector3(0, 0, 19.5f), new Vector3(16, 16, 10.5f), orange);
            AddBox(bvv, bvi, new Vector3(0, 0, 25.5f), new Vector3(18, 18, 1.4f), dark);
            // Cladding stripes, walkways & 3 transfer chutes
            AddBox(bvv, bvi, new Vector3(0, 8.2f, 20.5f), new Vector3(12, 0.5f, 3.2f), glass);
            AddBox(bvv, bvi, new Vector3(0, -8.2f, 20.5f), new Vector3(12, 0.5f, 3.2f), glass);
            AddBox(bvv, bvi, new Vector3(10.5f, 0, 16.5f), new Vector3(6, 4.2f, 5.0f), yellow);
            AddBox(bvv, bvi, new Vector3(-10.5f, 0, 16.5f), new Vector3(6, 4.2f, 5.0f), yellow);
            AddBox(bvv, bvi, new Vector3(0, 10.5f, 16.5f), new Vector3(4.2f, 6, 5.0f), dark);
            _bvIdx = bvi.Count;
            _bvVB = _device.CreateBuffer(bvv.ToArray().AsSpan(), BindFlags.VertexBuffer);
            _bvIB = _device.CreateBuffer(bvi.ToArray().AsSpan(), BindFlags.IndexBuffer);
        }

        // ------------------------------------------------------------------ frame

        void OnRenderFrame(object sender, EventArgs e)
        {
            double now = _clock.Elapsed.TotalSeconds;
            double rawFrameSec = _hasLastTime ? Math.Max(0.0, now - _lastTime) : 0.0;
            bool recordFrame = _hasLastTime;
            _hasLastTime = true;
            double gapMs = recordFrame ? rawFrameSec * 1000.0 : 16.67;
            _lastTime = now;
            float dt = MathF.Min(0.05f, (float)rawFrameSec);
            _fpsFrames++;
            _fpsTimer += rawFrameSec;
            if (_fpsTimer >= 0.5) {
                CurrentFps = (int)Math.Round(_fpsFrames / _fpsTimer);
                OnFpsUpdated?.Invoke(CurrentFps);
                _fpsFrames = 0; _fpsTimer = 0;
            }

            double t0 = _clock.Elapsed.TotalMilliseconds;
            float sdt = dt * (_driveTcs != null && _driveScale > 0f ? _driveScale : TimeScale);
            _beltAnimTime += dt;
            double tTick0 = _clock.Elapsed.TotalMilliseconds;
            OnFrameTick?.Invoke(sdt);
            double tickMs = _clock.Elapsed.TotalMilliseconds - tTick0;
            UpdateCamera(dt);
            UpdateExcavator(dt);

            _lastFrameAtlasMs = 0.0;
            _lastFrameDrawMs = 0.0;
            _lastFramePresentMs = 0.0;
            RenderScene();
            double totalCpuMs = Math.Max(0.0, _clock.Elapsed.TotalMilliseconds - t0);
            if (recordFrame) {
                _frameTimes.Record(rawFrameSec * 1000.0, totalCpuMs);

                int slot = _perfRingPos;
                _ringGapMs[slot] = gapMs;
                _ringCpuMs[slot] = totalCpuMs;
                _ringTickMs[slot] = tickMs;
                _ringDrawMs[slot] = _lastFrameDrawMs;
                _ringPresentMs[slot] = _lastFramePresentMs;
                _ringAtlasMs[slot] = _lastFrameAtlasMs;
                _perfRingPos = (slot + 1) % PerfRingCap;
                if (_perfRingCount < PerfRingCap) _perfRingCount++;

                if (gapMs >= 35.0 || totalCpuMs >= 30.0) {
                    _totalFrameSpikes++;
                    string msg = FormattableString.Invariant(
                        $"t={now:F2}s gap={gapMs:F1}ms cpu={totalCpuMs:F1}ms tick={tickMs:F1}ms draw={_lastFrameDrawMs:F1}ms atlas={_lastFrameAtlasMs:F1}ms present={_lastFramePresentMs:F1}ms ego={EgoControlActive} keys={ActiveEgoKeysText}");
                    if (_frameSpikes.Count >= 60) _frameSpikes.Dequeue();
                    _frameSpikes.Enqueue(msg);
                }
            }
        }

        void UpdateCamera(float dt)
        {
            if (EgoControlActive) {
                if (!_egoDirectPoseDriven) {
                    // Fallback visual-only pose smoothing when driven via worker snapshots instead of EgoKinematicsEngine
                    if (TryGetRawControlledPose(out double rx, out double ry, out double rz, out float ryaw, out float rpitch, out float rroll, out float rslew, out float rbpitch, out float rwspin)) {
                        if (!_egoVisInit) {
                            _egoVisX = rx; _egoVisY = ry; _egoVisZ = rz;
                            _egoVisYaw = ryaw; _egoVisPitch = rpitch; _egoVisRoll = rroll;
                            _egoVisSlew = rslew; _egoVisBoomPitch = rbpitch; _egoVisWheelSpin = rwspin;
                            _egoVisInit = true;
                        } else {
                            float k = 1f - MathF.Exp(-20f * Math.Clamp(dt, 0.001f, 0.1f));
                            _egoVisX += (rx - _egoVisX) * k;
                            _egoVisY += (ry - _egoVisY) * k;
                            _egoVisZ += (rz - _egoVisZ) * k;
                            _egoVisYaw = WrapAngle(_egoVisYaw + WrapAngle(ryaw - _egoVisYaw) * k);
                            _egoVisPitch += (rpitch - _egoVisPitch) * k;
                            _egoVisRoll += (rroll - _egoVisRoll) * k;
                            _egoVisSlew = WrapAngle(_egoVisSlew + WrapAngle(rslew - _egoVisSlew) * k);
                            _egoVisBoomPitch += (rbpitch - _egoVisBoomPitch) * k;
                            _egoVisWheelSpin = rwspin;
                        }
                    }
                }
                // While ego control is active, WASD/Arrows/Shift drive the excavator rather than panning the orbit camera.
                if (CameraMode == ViewportCameraMode.Orbit && FollowExcavator
                    && TryGetControlledPose(out double ex, out double ey, out double ez, out _, out _, out _, out _, out _)) {
                    Target = Vector3.Lerp(Target, new Vector3((float)ex, (float)ey, (float)ez + 15f), 1f - MathF.Exp(-5f * dt));
                }
                return;
            }
            _egoVisInit = false;
            float fast = (_keys.Contains(System.Windows.Input.Key.LeftShift) || _keys.Contains(System.Windows.Input.Key.RightShift)) ? 2.5f : 1.0f;
            float speed = OrbitDist * 0.7f * fast * dt;
            Vector3 f = LookDir();
            Vector3 flat = Vector3.Normalize(new Vector3(f.X, f.Y, 0));
            Vector3 right = new Vector3(flat.Y, -flat.X, 0);
            if (_keys.Contains(System.Windows.Input.Key.W) || _keys.Contains(System.Windows.Input.Key.Up)) Target += flat * speed;
            if (_keys.Contains(System.Windows.Input.Key.S) || _keys.Contains(System.Windows.Input.Key.Down)) Target -= flat * speed;
            if (_keys.Contains(System.Windows.Input.Key.D) || _keys.Contains(System.Windows.Input.Key.Right)) Target += right * speed;
            if (_keys.Contains(System.Windows.Input.Key.A) || _keys.Contains(System.Windows.Input.Key.Left)) Target -= right * speed;
            if (_keys.Contains(System.Windows.Input.Key.E)) Target.Z += speed * 0.5f;
            if (_keys.Contains(System.Windows.Input.Key.Q)) Target.Z -= speed * 0.5f;
            if (_chase) {   // chase camera of the time-lapse drive: behind and above the machine, turning with its heading
                float k = 1f - MathF.Exp(-2.5f * dt);
                Target = Vector3.Lerp(Target, new Vector3((float)ExcX, (float)ExcY, (float)ExcZ + 15f), 1f - MathF.Exp(-6f * dt));
                OrbitDist += (450f - OrbitDist) * k;
                Pitch += (-0.38f - Pitch) * k;
                Yaw += WrapAngle(ExcYaw + 0.6f - Yaw) * k;
            } else if (FollowExcavator) Target = Vector3.Lerp(Target, new Vector3((float)ExcX, (float)ExcY, (float)ExcZ + 15f), 1f - MathF.Exp(-5f * dt));
        }

        static float WrapAngle(float a) { while (a > MathF.PI) a -= MathF.PI * 2f; while (a < -MathF.PI) a += MathF.PI * 2f; return a; }

        void UpdateExcavator(float dt)
        {
            float sdt = dt * (_driveTcs != null && _driveScale > 0f ? _driveScale : TimeScale);
            ExcWheelSpin += dt * (_swingTcs != null && _cur.Cutting ? 5f : 1.2f);
            if (_driveTcs != null) { StepDrive(sdt); SimSeconds += sdt; }
            else if (_swingTcs != null) { StepSwing(sdt); SimSeconds += sdt; }
            UpdateTilt(dt);
        }

        void StepDrive(float sdt)
        {
            if (!_keepSlew) {
                float d = WrapAngle(0 - ExcSlew), st = SlewRate * sdt;
                ExcSlew = MathF.Abs(d) <= st ? 0 : WrapAngle(ExcSlew + MathF.Sign(d) * st);
            }
            ExcBoomPitch += (0 - ExcBoomPitch) * MathF.Min(1f, 0.1f * sdt);
            Vector2 pos = new Vector2((float)ExcX, (float)ExcY);
            while (_ri < _route.Count - 1 && Vector2.Distance(pos, _route[_ri]) < 8f) _ri++;
            Vector2 tgt = _route[_ri];
            bool last = _ri >= _route.Count - 1;
            float dist = Vector2.Distance(pos, tgt);
            if (last && dist < 0.4f) {
                if (_endHeading.HasValue) {
                    float e = WrapAngle(_endHeading.Value - ExcYaw), st = InPlaceTurnRate * sdt;
                    if (MathF.Abs(e) <= st) { ExcYaw = _endHeading.Value; FinishDrive(true); }
                    else ExcYaw = WrapAngle(ExcYaw + MathF.Sign(e) * st);
                } else FinishDrive(true);
                return;
            }
            float desired = MathF.Atan2(tgt.Y - pos.Y, tgt.X - pos.X);
            float err = WrapAngle(desired - ExcYaw);
            if (MathF.Abs(err) > 0.5f && dist > 1f) {
                float st = InPlaceTurnRate * sdt;
                ExcYaw = WrapAngle(ExcYaw + MathF.Sign(err) * MathF.Min(st, MathF.Abs(err)));
                return;
            }
            float step = MathF.Min(dist, DriveSpeed * sdt);
            float maxTurn = DriveSpeed / MathF.Max(10f, MinTurnRadius) * sdt;
            ExcYaw = WrapAngle(ExcYaw + Math.Clamp(err, -maxTurn, maxTurn));
            ExcX += MathF.Cos(ExcYaw) * step;
            ExcY += MathF.Sin(ExcYaw) * step;
        }

        void FinishDrive(bool ok) { var t = _driveTcs; _driveTcs = null; _chase = false; _driveScale = 0f; t?.TrySetResult(ok); }

        void StepSwing(float sdt)
        {
            _segT += sdt;
            float u = _cur.Seconds > 1e-3f ? MathF.Min(1f, _segT / _cur.Seconds) : 1f;
            float e = u * u * (3f - 2f * u);
            ExcSlew = _cur.SlewFrom + (_cur.SlewTo - _cur.SlewFrom) * e;
            ExcBoomPitch = _cur.PitchFrom + (_cur.PitchTo - _cur.PitchFrom) * e;
            if (u >= 1f) {
                if (_swings.Count > 0) { _cur = _swings.Dequeue(); _segT = 0; }
                else { var t = _swingTcs; _swingTcs = null; t?.TrySetResult(true); }
            }
        }

        void UpdateTilt(float dt)
        {
            if (_store == null) return;
            float c = MathF.Cos(ExcYaw), s = MathF.Sin(ExcYaw);
            float x = (float)ExcX, y = (float)ExcY;
            float zf = _store.SampleHeight(x + c * 24, y + s * 24), zb = _store.SampleHeight(x - c * 24, y - s * 24);
            float zl = _store.SampleHeight(x - s * 20, y + c * 20), zr = _store.SampleHeight(x + s * 20, y - c * 20);
            float tp = MathF.Atan2(zf - zb, 48f), tr = MathF.Atan2(zl - zr, 40f);
            float a = 1f - MathF.Exp(-4f * dt);
            ExcPitch += (tp - ExcPitch) * a;
            ExcRoll += (tr - ExcRoll) * a;
            ExcZ = (zf + zb + zl + zr) * 0.25f;
        }

        void RenderScene()
        {
            if (_ctx == null || _rtv == null) return;
            double drawStartMs = _clock.Elapsed.TotalMilliseconds;

            GetActiveCamera(out Vector3 camPos, out Vector3 camTarget, out float fovRad, out float nearM, out Vector3 focusCenter);
            _frameCamPos = camPos;
            _frameFogDist = _store != null ? (float)_store.WidthMetres * 1.4f : 14000f;
            GetViewProj(camPos, camTarget, fovRad, nearM, out Matrix4x4 view, out Matrix4x4 proj);
            Matrix4x4 vp = view * proj;
            Vector3 sunDir = Vector3.Normalize(new Vector3(-0.55f, -0.65f, 0.75f));

            float shadowHalf = CameraMode == ViewportCameraMode.Orbit
                ? Math.Clamp(OrbitDist * 0.85f, 260f, 1800f)
                : 320f;
            Matrix4x4 lightView = Matrix4x4.CreateLookAt(focusCenter + sunDir * 1200f, focusCenter, Vector3.UnitZ);
            Matrix4x4 lightProj = Matrix4x4.CreateOrthographicOffCenter(-shadowHalf, shadowHalf, -shadowHalf, shadowHalf, 50f, 3200f);
            Matrix4x4 lightVP = lightView * lightProj;
            const float shadowStrength = 0.46f;

            void DrawOpaqueItem(bool shadowPass, ID3D11Buffer vb, ID3D11Buffer ib, int indexCount, Matrix4x4 world)
            {
                if (vb == null || ib == null || indexCount <= 0) return;
                if (shadowPass) DrawShadowMesh(vb, ib, indexCount, world, lightVP);
                else DrawMesh(vb, ib, indexCount, world, vp, lightVP, sunDir, shadowStrength);
            }

            void DrawCable(bool shadowPass, Vector3 a, Vector3 b)
            {
                if (_cableVB == null) return;
                Vector3 d = b - a;
                float len = d.Length();
                if (len < 0.5f) return;
                Vector3 dir = d / len;
                Vector3 up = MathF.Abs(dir.Z) < 0.9f ? Vector3.UnitZ : Vector3.UnitX;
                Vector3 right = Vector3.Normalize(Vector3.Cross(up, dir));
                Vector3 nup = Vector3.Cross(dir, right);
                var cw = new Matrix4x4(
                    dir.X * len, dir.Y * len, dir.Z * len, 0f,
                    right.X, right.Y, right.Z, 0f,
                    nup.X, nup.Y, nup.Z, 0f,
                    a.X, a.Y, a.Z, 1f);
                DrawOpaqueItem(shadowPass, _cableVB, _cableIB, _cableIdx, cw);
            }

            void DrawExcavatorAt(bool shadowPass, double ex, double ey, double ez, float eyaw, float epitch, float eroll, float eslew, float ebpitch, float ewspin)
            {
                var tf = ExcavatorWheelKinematics.ComputeTransforms(_builtSpec, ex, ey, ez, eyaw, epitch, eroll, eslew, ebpitch, ewspin);
                if (_useExternalExcavator) {
                    if (_extUnderIdx > 0) DrawOpaqueItem(shadowPass, _extUnderVB, _extUnderIB, _extUnderIdx, tf.UndercarriageWorld);
                    if (_extSuperIdx > 0) DrawOpaqueItem(shadowPass, _extSuperVB, _extSuperIB, _extSuperIdx, tf.SuperstructureWorld);
                    if (_extSplitTier != MachineSplitTier.RigidFallback) {
                        Matrix4x4 extBoom = Matrix4x4.CreateRotationY(ebpitch) * Matrix4x4.CreateTranslation(_extBoomPivot) * tf.SuperstructureWorld;
                        if (_extBoomIdx > 0) DrawOpaqueItem(shadowPass, _extBoomVB, _extBoomIB, _extBoomIdx, extBoom);
                        Vector3 relWheel = _extWheelPivot - _extBoomPivot;
                        Matrix4x4 extWheel = Matrix4x4.CreateRotationY(ewspin) * Matrix4x4.CreateTranslation(relWheel) * extBoom;
                        if (_extWheelIdx > 0) DrawOpaqueItem(shadowPass, _extWheelVB, _extWheelIB, _extWheelIdx, extWheel);
                    }
                    return;
                }
                DrawOpaqueItem(shadowPass, _underVB, _underIB, _underIdx, tf.UndercarriageWorld);
                DrawOpaqueItem(shadowPass, _superVB, _superIB, _superIdx, tf.SuperstructureWorld);
                DrawOpaqueItem(shadowPass, _boomVB, _boomIB, _boomIdx, tf.BoomWorld);
                Vector3 spreaderTopLocal = tf.BoomRelHubLocal * 0.76f + new Vector3(0, 0, 8.0f);
                float towerH = (float)_builtSpec.Height;
                DrawCable(shadowPass, Vector3.Transform(new Vector3(-4, 5.0f, towerH), tf.SuperstructureWorld), Vector3.Transform(spreaderTopLocal + new Vector3(0, 3.0f, 0), tf.BoomWorld));
                DrawCable(shadowPass, Vector3.Transform(new Vector3(-4, -5.0f, towerH), tf.SuperstructureWorld), Vector3.Transform(spreaderTopLocal + new Vector3(0, -3.0f, 0), tf.BoomWorld));
                DrawOpaqueItem(shadowPass, _wheelVB, _wheelIB, _wheelIdx, tf.WheelWorld);
            }

            void DrawAllMachinesAndConveyors(bool shadowPass)
            {
                if (ShowHeroExcavator)
                    DrawExcavatorAt(shadowPass, ExcX, ExcY, ExcZ, ExcYaw, ExcPitch, ExcRoll, ExcSlew, ExcBoomPitch, ExcWheelSpin);
                for (int ei = 0; ei < _autoExcPoses.Count; ++ei) {
                    if (EgoControlActive && _egoVisInit && ei == ControlledExcavatorIndex) {
                        DrawExcavatorAt(shadowPass, _egoVisX, _egoVisY, _egoVisZ, _egoVisYaw, _egoVisPitch, _egoVisRoll, _egoVisSlew, _egoVisBoomPitch, _egoVisWheelSpin);
                        continue;
                    }
                    var ep = _autoExcPoses[ei];
                    float epitch = 0f, eroll = 0f;
                    var hSnap = _store?.LatestHeightSnapshot;
                    if (hSnap != null) {
                        float c = MathF.Cos(ep.Yaw), s = MathF.Sin(ep.Yaw);
                        float zf = hSnap.SampleHeight(ep.Pos.X + c * 24f, ep.Pos.Y + s * 24f);
                        float zb = hSnap.SampleHeight(ep.Pos.X - c * 24f, ep.Pos.Y - s * 24f);
                        float zl = hSnap.SampleHeight(ep.Pos.X - s * 20f, ep.Pos.Y + c * 20f);
                        float zr = hSnap.SampleHeight(ep.Pos.X + s * 20f, ep.Pos.Y - c * 20f);
                        epitch = MathF.Atan2(zf - zb, 48f);
                        eroll = MathF.Atan2(zl - zr, 40f);
                    } else if (_store != null) {
                        float c = MathF.Cos(ep.Yaw), s = MathF.Sin(ep.Yaw);
                        float zf = _store.SampleHeight(ep.Pos.X + c * 24f, ep.Pos.Y + s * 24f);
                        float zb = _store.SampleHeight(ep.Pos.X - c * 24f, ep.Pos.Y - s * 24f);
                        float zl = _store.SampleHeight(ep.Pos.X - s * 20f, ep.Pos.Y + c * 20f);
                        float zr = _store.SampleHeight(ep.Pos.X + s * 20f, ep.Pos.Y - c * 20f);
                        epitch = MathF.Atan2(zf - zb, 48f);
                        eroll = MathF.Atan2(zl - zr, 40f);
                    }
                    DrawExcavatorAt(shadowPass, ep.Pos.X, ep.Pos.Y, ep.Z, ep.Yaw, epitch, eroll, ep.BoomSlew, ep.BoomPitch, ep.WheelSpin);
                }
                if (_spUnderVB != null) {
                    foreach (var sp in _spreaderPoses) {
                        Matrix4x4 bswWorld = Matrix4x4.CreateRotationZ(sp.BswHeading) * Matrix4x4.CreateTranslation(sp.BswPos.X, sp.BswPos.Y, (float)sp.BswZ);
                        DrawOpaqueItem(shadowPass, _bswVB, _bswIB, _bswIdx, bswWorld);
                        Matrix4x4 spBase = Matrix4x4.CreateRotationZ(sp.Yaw) * Matrix4x4.CreateTranslation(sp.Pos.X, sp.Pos.Y, (float)sp.Z);
                        DrawOpaqueItem(shadowPass, _spUnderVB, _spUnderIB, _spUnderIdx, spBase);
                        Matrix4x4 spSuper = Matrix4x4.CreateRotationZ(sp.BoomSlew) * spBase;
                        DrawOpaqueItem(shadowPass, _spSuperVB, _spSuperIB, _spSuperIdx, spSuper);
                        Matrix4x4 spBoom = Matrix4x4.CreateRotationY(sp.BoomPitch) * Matrix4x4.CreateTranslation(_spreaderSpec.BoomPivotX, 0f, _spreaderSpec.BoomPivotZ) * spSuper;
                        DrawOpaqueItem(shadowPass, _spBoomVB, _spBoomIB, _spBoomIdx, spBoom);
                        float spLen = _spreaderSpec.BoomLengthM;
                        Vector3 mastTopL = Vector3.Transform(new Vector3(-1, 4.2f, _spreaderSpec.TowerHeightM), spSuper);
                        Vector3 mastTopR = Vector3.Transform(new Vector3(-1, -4.2f, _spreaderSpec.TowerHeightM), spSuper);
                        DrawCable(shadowPass, mastTopL, Vector3.Transform(new Vector3(spLen * 0.55f, 2.5f, 6.2f), spBoom));
                        DrawCable(shadowPass, mastTopR, Vector3.Transform(new Vector3(spLen * 0.55f, -2.5f, 6.2f), spBoom));
                        DrawCable(shadowPass, mastTopL, Vector3.Transform(new Vector3(spLen * 0.94f, 2.1f, 2.0f), spBoom));
                        DrawCable(shadowPass, mastTopR, Vector3.Transform(new Vector3(spLen * 0.94f, -2.1f, 2.0f), spBoom));
                    }
                }
                if (_hopperVB != null) {
                    foreach (var hp in _hopperPoses) {
                        Matrix4x4 hWorld = Matrix4x4.CreateRotationZ(hp.Heading) * Matrix4x4.CreateTranslation(hp.Pos.X, hp.Pos.Y, (float)hp.Z);
                        DrawOpaqueItem(shadowPass, _hopperVB, _hopperIB, _hopperIdx, hWorld);
                    }
                }
                if (_bridgeVB != null) {
                    foreach (var br in _bridgePoses) {
                        Vector3 d = br.End - br.Start;
                        float len = d.Length();
                        if (len < 1f) continue;
                        Vector3 dir = d / len;
                        Vector3 up = MathF.Abs(dir.Z) < 0.9f ? Vector3.UnitZ : Vector3.UnitX;
                        Vector3 right = Vector3.Normalize(Vector3.Cross(up, dir));
                        Vector3 nup = Vector3.Cross(dir, right);
                        var bWorld = new Matrix4x4(
                            dir.X * len, dir.Y * len, dir.Z * len, 0f,
                            right.X, right.Y, right.Z, 0f,
                            nup.X, nup.Y, nup.Z, 0f,
                            br.Start.X, br.Start.Y, br.Start.Z, 1f);
                        DrawOpaqueItem(shadowPass, _bridgeVB, _bridgeIB, _bridgeIdx, bWorld);
                    }
                }
                if (_bvVB != null && _bvPos.HasValue)
                    DrawOpaqueItem(shadowPass, _bvVB, _bvIB, _bvIdx, Matrix4x4.CreateTranslation(_bvPos.Value));
                if (_convVB != null && _convIdx > 0)
                    DrawOpaqueItem(shadowPass, _convVB, _convIB, _convIdx, Matrix4x4.Identity);
            }

            // 1. Directional Shadow Map Pass
            if (_shadowDsv != null && _shadowVS != null) {
                _ctx.PSSetShaderResource(1, null);
                _ctx.OMSetRenderTargets((ID3D11RenderTargetView)null, _shadowDsv);
                _ctx.RSSetViewport(new Viewport(0, 0, ShadowMapSize, ShadowMapSize, 0f, 1f));
                _ctx.ClearDepthStencilView(_shadowDsv, DepthStencilClearFlags.Depth, 1.0f, 0);
                _ctx.RSSetState(_rsShadow);
                _ctx.IASetInputLayout(_meshLayout);
                _ctx.IASetPrimitiveTopology(PrimitiveTopology.TriangleList);
                _ctx.VSSetShader(_shadowVS);
                _ctx.PSSetShader(null);
                _ctx.VSSetConstantBuffer(0, _shadowCB);
                DrawAllMachinesAndConveyors(shadowPass: true);
            }

            // 2. Main Render Pass
            _ctx.OMSetRenderTargets(_rtv, _dsv);
            _ctx.RSSetViewport(new Viewport(0, 0, _width, _height, 0f, 1f));
            _ctx.ClearRenderTargetView(_rtv, new Color4(0.75f, 0.83f, 0.90f, 1.0f));
            _ctx.ClearDepthStencilView(_dsv, DepthStencilClearFlags.Depth, 1.0f, 0);

            if (_shadowSrv != null) _ctx.PSSetShaderResource(1, _shadowSrv);

            if (_store != null && _heightSRV != null) {
                _ctx.RSSetState(_rsTerrain);
                _ctx.IASetInputLayout(_terrainLayout);
                _ctx.IASetPrimitiveTopology(PrimitiveTopology.TriangleList);
                _ctx.VSSetShader(_terrainVS);
                _ctx.PSSetShader(_terrainPS);
                _ctx.VSSetConstantBuffer(0, _terrainCB);
                _ctx.PSSetConstantBuffer(0, _terrainCB);
                BindCutPlane(camPos);
                _ctx.VSSetShaderResource(0, _heightSRV);
                _ctx.PSSetShaderResource(0, _heightSRV);
                if (_deltaSRV != null) _ctx.PSSetShaderResource(2, _deltaSRV);
                BindSurfaceTextures();

                float maxExtent = (float)Math.Max(_store.WidthMetres, _store.HeightMetres);
                if (_builtFineRadius != FineRadius) BuildCenterMesh();
                var steps = ClipmapLayout.Steps(_builtFineRadius, maxExtent);

                for (int li = steps.Count - 1; li >= 0; --li) {
                    float step = steps[li];
                    float snapX = MathF.Round(focusCenter.X / step) * step;
                    float snapY = MathF.Round(focusCenter.Y / step) * step;
                    var cb = new TerrainCB {
                        ViewProj = Matrix4x4.Transpose(vp),
                        LightViewProj = Matrix4x4.Transpose(lightVP),
                        CamPos = new Vector4(camPos, (float)_store.ZMin),
                        RingOrigin = new Vector4(snapX, snapY, step, (float)_store.ZMax),
                        TileMeta = new Vector4(_store.TilesX, _store.TilesY, DgmTileStore.TileSize, (float)_store.ZRef),
                        SunDir = new Vector4(sunDir, (float)_store.WidthMetres * 1.4f),
                        GeoDip = new Vector4((float)DgmTileStore.DipSlopeX, (float)DgmTileStore.DipSlopeY, (float)(_store.WidthMetres * 0.5), (float)(_store.HeightMetres * 0.5)),
                        ViewMeta = new Vector4(ViewMode, shadowStrength, EnableTerrainShadowsAndAo ? 1f : 0f, 0),
                        OrthoMeta = _orthoMeta,
                        TexMeta = new Vector4(OrthoPhotoEnabled && _orthoSRV != null ? 1f : 0f, MaterialsEnabled && _matSRV != null ? 1f : 0f, AerialDerivedMaterials ? 1f : 0f, ClipToOsmBoundary && _clipMaskSRV != null ? 1f : 0f)
                    };
                    _ctx.UpdateSubresource(cb, _terrainCB);
                    _ctx.IASetVertexBuffer(0, li == 0 ? _centerVB : _ringVB, (uint)Marshal.SizeOf<Vector2>());
                    if (li == 0) {
                        _ctx.IASetIndexBuffer(_centerIB, Format.R32_UInt, 0);
                        _ctx.DrawIndexed((uint)_centerIndices, 0, 0);
                    } else {
                        _ctx.IASetIndexBuffer(_ringIB, Format.R32_UInt, 0);
                        _ctx.DrawIndexed((uint)_ringIndices, 0, 0);
                    }
                }

                if (ShowExactCutAtlas && ViewMode <= 2 && _cutAtlasBatches.Count > 0 && _cutAtlasVS != null) {
                    double a0 = _clock.Elapsed.TotalMilliseconds;
                    DrawExactCutAtlasBatches(vp, lightVP, camPos, sunDir, shadowStrength);
                    _lastFrameAtlasMs = _clock.Elapsed.TotalMilliseconds - a0;
                }
            }

            _ctx.RSSetState(_rsMesh);
            _ctx.IASetInputLayout(_meshLayout);
            _ctx.IASetPrimitiveTopology(PrimitiveTopology.TriangleList);
            _ctx.VSSetShader(_meshVS);
            _ctx.PSSetShader(_meshPS);
            _ctx.VSSetConstantBuffer(0, _meshCB);
            _ctx.PSSetConstantBuffer(0, _meshCB);

            void DrawTranslucentSurface(ID3D11Buffer vb, ID3D11Buffer ib, int count, float alpha, bool noDepth)
            {
                if (vb == null || count <= 0) return;
                _ctx.OMSetBlendState(_blendAlpha);
                _ctx.OMSetDepthStencilState(noDepth ? _dssNoDepth : _dssNoWrite);
                _ctx.RSSetState(_rsNoCull);
                DrawMesh(vb, ib, count, Matrix4x4.Identity, vp, lightVP, sunDir, 0f, alpha);
                _ctx.OMSetBlendState(null);
                _ctx.OMSetDepthStencilState(null);
                _ctx.RSSetState(_rsMesh);
            }

            if (_cutFaceIdx > 0) {   // opaque: alpha 0.98 takes the plain lighting of the mesh shader, without specular light
                _ctx.RSSetState(_rsNoCull);
                DrawMesh(_cutFaceVB, _cutFaceIB, _cutFaceIdx, Matrix4x4.Identity, vp, lightVP, sunDir, 0f, 0.98f);
                _ctx.RSSetState(_rsMesh);
            }
            if (ShowSubsurface) DrawTranslucentSurface(_ssVB, _ssIB, _ssIdx, 0.22f, true);
            if (ShowSection) DrawTranslucentSurface(_secVB, _secIB, _secIdx, 0.85f, true);
            if (ShowWaterTable) DrawTranslucentSurface(_wtVB, _wtIB, _wtIdx, 0.36f, true);
            if (ShowSlipSurface) DrawTranslucentSurface(_slipVB, _slipIB, _slipIdx, 0.72f, true);
            if (ShowCertifiedSlope) DrawTranslucentSurface(_certVB, _certIB, _certIdx, 0.78f, true);
            if (ShowDrawdownMap) DrawTranslucentSurface(_ddVB, _ddIB, _ddIdx, 0.52f, false);
            if (ShowSubsidenceMap) DrawTranslucentSurface(_subVB, _subIB, _subIdx, 0.48f, false);
            if (ShowDesignSurface) DrawTranslucentSurface(_designVB, _designIB, _designIdx, 0.45f, true);
            if (ShowPushbackPhases) DrawTranslucentSurface(_pushVB, _pushIB, _pushIdx, 0.50f, false);
            if (ShowRadarOverlay) DrawTranslucentSurface(_radarVB, _radarIB, _radarIdx, 0.56f, false);
            if (ShowPitLakeBackfill && _lakeDumpVB != null && _lakeDumpIdx > 0) {
                _ctx.RSSetState(_rsNoCull);
                DrawMesh(_lakeDumpVB, _lakeDumpIB, _lakeDumpIdx, Matrix4x4.Identity, vp, lightVP, sunDir, 0f, 1.0f);
                _ctx.RSSetState(_rsMesh);
            }
            if (ShowPitLake) DrawTranslucentSurface(_lakeVB, _lakeIB, _lakeIdx, 0.65f, false);
            if (ShowScanSurface && _scanVB != null && _scanIdx > 0) {
                DrawTranslucentSurface(_scanVB, _scanIB, _scanIdx, 0.78f, false);
                if (ShowScanWireframe && _scanWireVB != null && _rsWire != null) {
                    _ctx.RSSetState(_rsWire);
                    DrawMesh(_scanWireVB, _scanIB, _scanIdx, Matrix4x4.Identity, vp, lightVP, sunDir, 0f, 1.0f);
                    _ctx.RSSetState(_rsMesh);
                }
            }

            DrawAllMachinesAndConveyors(shadowPass: false);
            if (_pendingSweepVB != null && _pendingSweepIdx > 0)
                DrawTranslucentSurface(_pendingSweepVB, _pendingSweepIB, _pendingSweepIdx, 0.34f, false);
            UpdateAndDrawParticles(vp, lightVP, sunDir);

            if (_ovVB != null && _ovIdx > 0) DrawMesh(_ovVB, _ovIB, _ovIdx, Matrix4x4.Identity, vp, lightVP, sunDir, shadowStrength);
            if (_markVB != null && _markIdx > 0) DrawMesh(_markVB, _markIB, _markIdx, Matrix4x4.Identity, vp, lightVP, sunDir, 0f);
            if (_volVB != null && _volIdx > 0 && VolumeOverlayAlpha > 0.005f) {
                _ctx.OMSetBlendState(_blendAlpha);
                _ctx.OMSetDepthStencilState(_dssNoWrite);
                _ctx.RSSetState(_rsMesh); // front-face cull avoids double-layering closed volume shells
                DrawMesh(_volVB, _volIB, _volIdx, Matrix4x4.Identity, vp, lightVP, sunDir, 0f, VolumeOverlayAlpha);
                _ctx.OMSetBlendState(null);
                _ctx.OMSetDepthStencilState(null);
            }

            _ctx.PSSetShaderResource(1, null);
            double presStartMs = _clock.Elapsed.TotalMilliseconds;
            _lastFrameDrawMs = presStartMs - drawStartMs;
            _swapChain.Present(1, PresentFlags.None);
            _lastFramePresentMs = _clock.Elapsed.TotalMilliseconds - presStartMs;
        }

        void DrawExactCutAtlasBatches(Matrix4x4 vp, Matrix4x4 lightVP, Vector3 camPos, Vector3 sunDir, float shadowStrength)
        {
            if (_cutAtlasBatches.Count == 0 || _store == null) return;

            var cb = new CutAtlasCB {
                ViewProj = Matrix4x4.Transpose(vp),
                LightViewProj = Matrix4x4.Transpose(lightVP),
                CamPos = new Vector4(camPos, (float)_store.ZMin),
                TileMeta = new Vector4(_store.TilesX, _store.TilesY, DgmTileStore.TileSize, (float)_store.ZRef),
                SunDir = new Vector4(sunDir, _frameFogDist),
                GeoDip = new Vector4((float)DgmTileStore.DipSlopeX, (float)DgmTileStore.DipSlopeY, (float)(_store.WidthMetres * 0.5), (float)(_store.HeightMetres * 0.5)),
                ViewMeta = new Vector4(ViewMode, shadowStrength, EnableTerrainShadowsAndAo ? 1f : 0f, (float)_store.ZMax),
                TexMeta = new Vector4(0, MaterialsEnabled && _matSRV != null ? 1f : 0f, AerialDerivedMaterials ? 1f : 0f, 0)
            };
            _ctx.UpdateSubresource(cb, _cutAtlasCB);
            _ctx.RSSetState(_rsCutAtlas);
            _ctx.IASetInputLayout(_cutAtlasLayout);
            _ctx.IASetPrimitiveTopology(PrimitiveTopology.TriangleList);
            _ctx.VSSetShader(_cutAtlasVS);
            _ctx.PSSetShader(_cutAtlasPS);
            _ctx.VSSetConstantBuffer(0, _cutAtlasCB);
            _ctx.PSSetConstantBuffer(0, _cutAtlasCB);
            _ctx.PSSetShaderResource(0, _heightSRV);
            if (_shadowSrv != null) _ctx.PSSetShaderResource(1, _shadowSrv);
            _ctx.PSSetShaderResource(3, _cutTexSRV);
            _ctx.PSSetSampler(0, _cutSampler);
            BindSurfaceTextures();

            uint stride = (uint)Marshal.SizeOf<VertexPNUV>();
            for (int i = 0; i < _cutAtlasBatches.Count; ++i) {
                var b = _cutAtlasBatches[i];
                if (b.VB == null || b.IndexCount <= 0) continue;
                _ctx.IASetVertexBuffer(0, b.VB, stride);
                _ctx.IASetIndexBuffer(b.IB, Format.R32_UInt, 0);
                _ctx.DrawIndexed((uint)b.IndexCount, 0, 0);
            }
            _ctx.PSSetShaderResource(3, null);
        }

        void UpdateAndDrawParticles(Matrix4x4 vp, Matrix4x4 lightVP, Vector3 sunDir)
        {
            var pv = new List<VertexPNColor>();
            var pi = new List<uint>();
            var dv = new List<VertexPNColor>();
            var di = new List<uint>();

            void EmitWheelDust(double ex, double ey, double ez, float yaw, float slew, float pitch)
            {
                var tf = ExcavatorWheelKinematics.ComputeTransforms(_builtSpec, ex, ey, ez, yaw, 0f, 0f, slew, pitch, 0f);
                float wx = (float)tf.WheelHubCenter.x;
                float wy = (float)tf.WheelHubCenter.y;
                float wz = (float)tf.WheelHubCenter.z - (float)_builtSpec.Wheel * 0.25f;
                for (int k = 0; k < 10; ++k) {
                    float ph = (_beltAnimTime * 2.2f + k * 0.31f) % 1f;
                    float ang = k * 0.85f + _beltAnimTime * 1.4f;
                    var pos = new Vector3(wx + MathF.Cos(ang) * (2.5f + ph * 5.5f), wy + MathF.Sin(ang) * (2.5f + ph * 5.5f), wz - ph * ph * 11f + MathF.Sin(ph * MathF.PI) * 2.2f);
                    var col = k % 3 == 0 ? new Vector3(0.22f, 0.19f, 0.16f) : new Vector3(0.84f, 0.69f, 0.44f);
                    float sz = 1.0f + (k % 3) * 0.28f;
                    AddBox(pv, pi, pos, new Vector3(sz, sz, sz), col);
                }
                for (int k = 0; k < 6; ++k) {
                    float ph = (_beltAnimTime * 0.85f + k * 0.17f) % 1f;
                    float ang = k * 1.05f + _beltAnimTime * 0.4f;
                    float r = 3.5f + ph * 9.0f;
                    var pos = new Vector3(wx + MathF.Cos(ang) * r, wy + MathF.Sin(ang) * r, wz + ph * 6.5f - 2.0f);
                    float puff = 2.4f + ph * 4.4f;
                    AddOctahedron(dv, di, pos, new Vector3(puff, puff, puff * 0.72f), new Vector3(0.84f, 0.77f, 0.64f));
                }
            }

            if (ShowHeroExcavator && _swingTcs != null && _cur.Cutting)
                EmitWheelDust(ExcX, ExcY, ExcZ, ExcYaw, ExcSlew, ExcBoomPitch);
            foreach (var ep in _autoExcPoses)
                if (ep.IsCutting)
                    EmitWheelDust(ep.Pos.X, ep.Pos.Y, ep.Z, ep.Yaw, ep.BoomSlew, ep.BoomPitch);

            if (_hasActiveFlow || _autoExcPoses.Count > 0) {
                foreach (var sp in _spreaderPoses) {
                    float a = sp.Yaw + sp.BoomSlew;
                    float r = (float)SpreaderAgent.BoomLengthM;
                    float tx = sp.Pos.X + MathF.Cos(a) * r;
                    float ty = sp.Pos.Y + MathF.Sin(a) * r;
                    float tipZ = (float)sp.Z + 17f - MathF.Sin(sp.BoomPitch) * r;
                    float gZ = _store != null ? _store.SampleHeight(Math.Clamp(tx, 10f, (float)_store.WidthMetres - 10f), Math.Clamp(ty, 10f, (float)_store.HeightMetres - 10f)) : tipZ - 14f;
                    float drop = Math.Clamp(tipZ - gZ, 4f, 35f);
                    for (int k = 0; k < 12; ++k) {
                        float ph = (_beltAnimTime * 1.5f + k * 0.083f) % 1f;
                        float spread = ph * 4.5f;
                        float ang = k * 1.1f;
                        var pos = new Vector3(tx + MathF.Cos(a) * ph * 10f + MathF.Cos(ang) * spread,
                            ty + MathF.Sin(a) * ph * 10f + MathF.Sin(ang) * spread,
                            tipZ - ph * ph * drop);
                        float sz = 1.2f + ph * 0.8f;
                        AddBox(pv, pi, pos, new Vector3(sz, sz, sz), new Vector3(0.80f, 0.65f, 0.39f));
                    }
                    for (int k = 0; k < 6; ++k) {
                        float ph = (_beltAnimTime * 0.75f + k * 0.166f) % 1f;
                        float ang = k * 1.05f - _beltAnimTime * 0.3f;
                        float rad = 2.5f + ph * 10f;
                        var pos = new Vector3(tx + MathF.Cos(a) * 9.5f + MathF.Cos(ang) * rad,
                            ty + MathF.Sin(a) * 9.5f + MathF.Sin(ang) * rad,
                            gZ + 2.0f + ph * 7.5f);
                        float puff = 2.8f + ph * 5.2f;
                        AddOctahedron(dv, di, pos, new Vector3(puff, puff, puff * 0.65f), new Vector3(0.82f, 0.74f, 0.60f));
                    }
                }
            }

            if (pi.Count > 0) {
                _partVB?.Dispose(); _partIB?.Dispose();
                _partIdx = pi.Count;
                _partVB = _device.CreateBuffer(pv.ToArray().AsSpan(), BindFlags.VertexBuffer);
                _partIB = _device.CreateBuffer(pi.ToArray().AsSpan(), BindFlags.IndexBuffer);
                DrawMesh(_partVB, _partIB, _partIdx, Matrix4x4.Identity, vp, lightVP, sunDir, 0f);
            }
            if (di.Count > 0) {
                _dustVB?.Dispose(); _dustIB?.Dispose();
                _dustIdx = di.Count;
                _dustVB = _device.CreateBuffer(dv.ToArray().AsSpan(), BindFlags.VertexBuffer);
                _dustIB = _device.CreateBuffer(di.ToArray().AsSpan(), BindFlags.IndexBuffer);
                _ctx.OMSetBlendState(_blendAlpha);
                _ctx.OMSetDepthStencilState(_dssNoWrite);
                DrawMesh(_dustVB, _dustIB, _dustIdx, Matrix4x4.Identity, vp, lightVP, sunDir, 0f, 0.16f);
                _ctx.OMSetBlendState(null);
                _ctx.OMSetDepthStencilState(null);
            }
        }

        public byte[] CapturePng()
        {
            if (_device == null || _swapChain == null || _width <= 0 || _height <= 0) return null;
            using var back = _swapChain.GetBuffer<ID3D11Texture2D>(0);
            var desc = back.Description;
            desc.Usage = ResourceUsage.Staging;
            desc.BindFlags = BindFlags.None;
            desc.CPUAccessFlags = CpuAccessFlags.Read;
            desc.MiscFlags = ResourceOptionFlags.None;
            using var staging = _device.CreateTexture2D(desc);
            _ctx.CopyResource(staging, back);
            var mapped = _ctx.Map(staging, 0, MapMode.Read, Vortice.Direct3D11.MapFlags.None);
            try {
                int w = (int)desc.Width, h = (int)desc.Height, stride = w * 4;
                byte[] pixels = new byte[stride * h];
                for (int y = 0; y < h; ++y)
                    Marshal.Copy(IntPtr.Add(mapped.DataPointer, y * (int)mapped.RowPitch), pixels, y * stride, stride);
                var bmp = System.Windows.Media.Imaging.BitmapSource.Create(
                    w, h, 96, 96, System.Windows.Media.PixelFormats.Bgra32, null, pixels, stride);
                var enc = new System.Windows.Media.Imaging.PngBitmapEncoder();
                enc.Frames.Add(System.Windows.Media.Imaging.BitmapFrame.Create(bmp));
                using var ms = new MemoryStream();
                enc.Save(ms);
                return ms.ToArray();
            } finally {
                _ctx.Unmap(staging, 0);
            }
        }

        void DrawShadowMesh(ID3D11Buffer vb, ID3D11Buffer ib, int indexCount, Matrix4x4 world, Matrix4x4 lightVP)
        {
            var cb = new ShadowCB { LightWorldViewProj = Matrix4x4.Transpose(world * lightVP) };
            _ctx.UpdateSubresource(cb, _shadowCB);
            _ctx.IASetVertexBuffer(0, vb, (uint)Marshal.SizeOf<VertexPNColor>());
            _ctx.IASetIndexBuffer(ib, Format.R32_UInt, 0);
            _ctx.DrawIndexed((uint)indexCount, 0, 0);
        }

        void DrawMesh(ID3D11Buffer vb, ID3D11Buffer ib, int indexCount, Matrix4x4 world, Matrix4x4 vp, Matrix4x4 lightVP, Vector3 sunDir, float shadowStrength, float alpha = 0f)
        {
            var cb = new MeshCB {
                WorldViewProj = Matrix4x4.Transpose(world * vp),
                World = Matrix4x4.Transpose(world),
                LightViewProj = Matrix4x4.Transpose(lightVP),
                SunDir = new Vector4(sunDir, alpha),
                ShadowParams = new Vector4(shadowStrength, _beltAnimTime, _frameFogDist, EnableTerrainShadowsAndAo ? 1f : 0f),
                CamPos = new Vector4(_frameCamPos, _store != null ? (float)_store.ZRef : 0f)
            };
            _ctx.UpdateSubresource(cb, _meshCB);
            _ctx.IASetVertexBuffer(0, vb, (uint)Marshal.SizeOf<VertexPNColor>());
            _ctx.IASetIndexBuffer(ib, Format.R32_UInt, 0);
            _ctx.DrawIndexed((uint)indexCount, 0, 0);
        }

        void CreateRenderTargets()
        {
            using var back = _swapChain.GetBuffer<ID3D11Texture2D>(0);
            _rtv = _device.CreateRenderTargetView(back);
            _depthTex = _device.CreateTexture2D(new Texture2DDescription {
                Width = (uint)_width, Height = (uint)_height, MipLevels = 1, ArraySize = 1,
                Format = Format.D32_Float, SampleDescription = new SampleDescription(1, 0), BindFlags = BindFlags.DepthStencil
            });
            _dsv = _device.CreateDepthStencilView(_depthTex);
        }

        void ResizeSwapChain(int w, int h)
        {
            if (_swapChain == null) return;
            _width = w; _height = h;
            _ctx.OMSetRenderTargets((ID3D11RenderTargetView)null, null);
            _rtv?.Dispose(); _dsv?.Dispose(); _depthTex?.Dispose();
            _swapChain.ResizeBuffers(2, (uint)_width, (uint)_height, Format.B8G8R8A8_UNorm, SwapChainFlags.None);
            CreateRenderTargets();
        }

        void DisposeD3D11()
        {
            ClearCutAtlasCache();
            DisposeExternalExcavatorBuffers();
            _heightSRV?.Dispose(); _heightArray?.Dispose(); _deltaSRV?.Dispose(); _deltaArray?.Dispose();
            _underVB?.Dispose(); _underIB?.Dispose(); _superVB?.Dispose(); _superIB?.Dispose();
            _boomVB?.Dispose(); _boomIB?.Dispose(); _wheelVB?.Dispose(); _wheelIB?.Dispose();
            _spUnderVB?.Dispose(); _spUnderIB?.Dispose(); _spSuperVB?.Dispose(); _spSuperIB?.Dispose();
            _spBoomVB?.Dispose(); _spBoomIB?.Dispose(); _bswVB?.Dispose(); _bswIB?.Dispose();
            _hopperVB?.Dispose(); _hopperIB?.Dispose(); _bridgeVB?.Dispose(); _bridgeIB?.Dispose(); _cableVB?.Dispose(); _cableIB?.Dispose();
            _bvVB?.Dispose(); _bvIB?.Dispose(); _convVB?.Dispose(); _convIB?.Dispose(); _partVB?.Dispose(); _partIB?.Dispose(); _dustVB?.Dispose(); _dustIB?.Dispose();
            _ovVB?.Dispose(); _ovIB?.Dispose(); _volVB?.Dispose(); _volIB?.Dispose();
            _markVB?.Dispose(); _markIB?.Dispose();
            _pendingSweepVB?.Dispose(); _pendingSweepIB?.Dispose();
            _centerVB?.Dispose(); _centerIB?.Dispose(); _ringVB?.Dispose(); _ringIB?.Dispose();
            _terrainCB?.Dispose(); _meshCB?.Dispose(); _shadowCB?.Dispose(); _cutAtlasCB?.Dispose();
            _rsTerrain?.Dispose(); _rsMesh?.Dispose(); _rsNoCull?.Dispose(); _rsShadow?.Dispose(); _rsCutAtlas?.Dispose(); _rsWire?.Dispose();
            _cutSampler?.Dispose(); _cutTexSRV?.Dispose(); _cutTex?.Dispose();
            _orthoSRV?.Dispose(); _orthoTex?.Dispose(); _matSRV?.Dispose(); _matTex?.Dispose(); _clipMaskSRV?.Dispose(); _clipMaskTex?.Dispose(); _texSampler?.Dispose();
            _shadowSrv?.Dispose(); _shadowDsv?.Dispose(); _shadowTex?.Dispose(); _shadowVS?.Dispose();
            _blendAlpha?.Dispose(); _dssNoWrite?.Dispose(); _dssNoDepth?.Dispose();
            _ssVB?.Dispose(); _ssIB?.Dispose(); _secVB?.Dispose(); _secIB?.Dispose(); _wtVB?.Dispose(); _wtIB?.Dispose(); _cutFaceVB?.Dispose(); _cutFaceIB?.Dispose(); _cutPlaneCB?.Dispose();
            _ddVB?.Dispose(); _ddIB?.Dispose(); _slipVB?.Dispose(); _slipIB?.Dispose(); _certVB?.Dispose(); _certIB?.Dispose();
            _lakeVB?.Dispose(); _lakeIB?.Dispose(); _lakeDumpVB?.Dispose(); _lakeDumpIB?.Dispose(); _subVB?.Dispose(); _subIB?.Dispose();
            _designVB?.Dispose(); _designIB?.Dispose(); _pushVB?.Dispose(); _pushIB?.Dispose(); _radarVB?.Dispose(); _radarIB?.Dispose();
            _scanVB?.Dispose(); _scanWireVB?.Dispose(); _scanIB?.Dispose();
            _terrainLayout?.Dispose(); _meshLayout?.Dispose(); _cutAtlasLayout?.Dispose();
            _terrainVS?.Dispose(); _terrainPS?.Dispose(); _meshVS?.Dispose(); _meshPS?.Dispose(); _cutAtlasVS?.Dispose(); _cutAtlasPS?.Dispose();
            _rtv?.Dispose(); _dsv?.Dispose(); _depthTex?.Dispose();
            _swapChain?.Dispose(); _ctx?.Dispose(); _device?.Dispose();
        }

        [DllImport("user32.dll", SetLastError = true)]
        static extern IntPtr CreateWindowEx(int exStyle, string cls, string name, int style, int x, int y, int w, int h, IntPtr parent, IntPtr menu, IntPtr inst, IntPtr param);
        [DllImport("user32.dll")] static extern bool DestroyWindow(IntPtr hwnd);
        [DllImport("user32.dll")] static extern IntPtr SetCapture(IntPtr hwnd);
        [DllImport("user32.dll")] static extern bool ReleaseCapture();
        [DllImport("user32.dll")] static extern IntPtr SetFocus(IntPtr hwnd);
        [DllImport("user32.dll")] static extern short GetAsyncKeyState(int vKey);
        [DllImport("user32.dll")] static extern IntPtr GetForegroundWindow();
        [DllImport("user32.dll")] static extern IntPtr GetAncestor(IntPtr hwnd, uint gaFlags);
    }
}


