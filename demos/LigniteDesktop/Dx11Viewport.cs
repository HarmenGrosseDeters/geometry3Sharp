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
        struct TerrainCB
        {
            public Matrix4x4 ViewProj;
            public Matrix4x4 LightViewProj;
            public Vector4 CamPos;      // xyz = camPos, w = zMin
            public Vector4 RingOrigin;  // xy = snapped origin, z = stepMetres, w = zMax
            public Vector4 TileMeta;    // x = tilesX, y = tilesY, z = tileSize (1000), w = zRef
            public Vector4 SunDir;      // xyz = sun dir, w = fogDist
            public Vector4 GeoDip;      // xy = dip slope (NW), zw = pit centre (x, y)
            public Vector4 ViewMeta;    // x = viewMode, y = shadowStrength
        }

        [StructLayout(LayoutKind.Sequential)]
        struct MeshCB
        {
            public Matrix4x4 WorldViewProj;
            public Matrix4x4 World;
            public Matrix4x4 LightViewProj;
            public Vector4 SunDir;       // xyz = sun dir, w = alpha (0 => 1)
            public Vector4 ShadowParams; // x = shadowStrength, y = beltAnimTime
        }

        [StructLayout(LayoutKind.Sequential)]
        struct ShadowCB { public Matrix4x4 LightWorldViewProj; }

        const int ShadowMapSize = 2048;

        const string ShadowHlsl = @"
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

        const string TerrainHlsl = @"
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
};

Texture2DArray<float> HeightTiles : register(t0);
Texture2D<float> ShadowMap : register(t1);
Texture2DArray<float> DeltaTiles : register(t2);   // height change since the original DGM, R16_SNORM: value * (zMax - zMin) metres

struct VSIn { float2 GridPos : POSITION; };
struct PSIn {
    float4 Pos : SV_POSITION;
    float3 WorldPos : TEXCOORD0;
    float3 Normal : TEXCOORD1;
};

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
    // 3D tilted geological horizon (NW regional dip + Erftsprung-style fault throw) matching DgmTileStore.LocalHorizonZRef
    float faultT = saturate(((wp.x - GeoDip.z) * 0.7 - (wp.y - GeoDip.w) * 0.7 - 1200.0) / 300.0);
    float zRefLocal = TileMeta.w + GeoDip.x * (wp.x - GeoDip.z) + GeoDip.y * (wp.y - GeoDip.w) - 25.0 * faultT;
    float depth = zRefLocal - wp.z;
    float3 c;
    if (depth < 25.0 && n.z >= 0.92)
        c = lerp(float3(0.34, 0.40, 0.21), float3(0.27, 0.34, 0.17), saturate(depth * 0.04));      // fields, grass and woods on the original level and the dumps
    else if (depth < 0.0)  c = float3(0.50, 0.44, 0.30);                                              // steep dump faces
    else if (depth < 4.0)  c = float3(0.50, 0.40, 0.26);                                              // top soil
    else if (depth < 15.0) c = float3(0.78, 0.66, 0.42);                                              // loess
    else if (depth < 30.0) c = float3(0.88, 0.82, 0.60);                                              // gravel
    else if (depth < 48.0) c = float3(0.93, 0.89, 0.72);                                              // white sand
    else if (depth < 62.0) c = float3(0.52, 0.55, 0.58);                                              // grey clay
    else if (depth < 85.0) c = float3(0.86, 0.79, 0.57);                                              // sand
    else if (depth < 100.0) c = float3(0.47, 0.35, 0.25);                                             // brown clay
    else if (depth < 125.0) c = float3(0.90, 0.84, 0.64);                                             // gravel and sand
    else if (depth < 150.0) c = float3(0.58, 0.58, 0.55);                                             // grey silt
    else if (depth < 180.0) c = float3(0.88, 0.80, 0.58);                                             // sand
    else if (depth < 200.0) c = float3(0.42, 0.31, 0.22);                                             // dark clay
    else if (depth < 235.0) c = float3(0.84, 0.77, 0.56);                                             // sand
    else if (depth < 260.0) c = float3(0.50, 0.46, 0.40);                                             // grey-brown clay
    else if (depth < 300.0) c = float3(0.62, 0.50, 0.34);
    else if (depth < 330.0) c = float3(0.86, 0.78, 0.56);
    else if (depth < 347.0) c = float3(0.55, 0.56, 0.58);
    else if (depth < 372.0) c = float3(0.065, 0.060, 0.055);                                         // Hauptfloez upper bench
    else if (depth < 376.0) c = float3(0.54, 0.50, 0.44);                                            // Zwischenmittel clay/sand parting
    else if (depth < 417.0) c = float3(0.065, 0.060, 0.055);                                         // Hauptfloez lower bench
    else c = float3(0.74, 0.68, 0.52);                                                                 // Liegendes sand/clay below seam
    float lines = 0.94 + 0.06 * sin(depth * 2.1);
    float grain = frac(sin(dot(floor(wp.xy * 0.25), float2(12.9898, 78.233))) * 43758.5453);
    float spoilBlend = saturate((dz - 0.15) / 0.45);
    if (ViewMeta.x > 0.5 && ViewMeta.x < 1.5) {
        // Lagerstaette / Coal-seam overburden thickness mode
        float ob = 347.0 - depth;
        float iso = abs(frac(ob / 25.0) - 0.5);
        float lineMask = smoothstep(0.03, 0.08, iso);
        if (depth >= 347.0 && depth < 372.0 || depth >= 376.0 && depth < 417.0)
            c = float3(0.08, 0.08, 0.10) + float3(0.25, 0.18, 0.02) * (1.0 - lineMask); // exposed Hauptfloez
        else if (depth >= 372.0 && depth < 376.0)
            c = float3(0.25, 0.75, 0.85);                                              // Zwischenmittel parting
        else if (depth >= 417.0)
            c = float3(0.42, 0.36, 0.30);                                              // Liegendes below seam
        else {
            float t = saturate(ob / 347.0);
            float3 shallow = float3(0.95, 0.65, 0.12);
            float3 mid = float3(0.22, 0.62, 0.68);
            float3 deep = float3(0.18, 0.26, 0.48);
            c = t < 0.4 ? lerp(shallow, mid, t / 0.4) : lerp(mid, deep, (t - 0.4) / 0.6);
            c *= 0.65 + 0.35 * lineMask;
        }
        if (faultT > 0.05 && faultT < 0.95) c = lerp(c, float3(0.95, 0.25, 0.25), 0.75); // Erftsprung fault trace
    }
    // Dumped spoil (Kippenmaterial, dz > +0.15 m): homogenized sandy-loamy overburden, never painted with virgin geological strata or coal bands
    if (spoilBlend > 0.001) {
        float3 spoilFlat = float3(0.76, 0.65, 0.46);
        float3 spoilSlope = float3(0.65, 0.53, 0.36);
        float3 spoilCol = lerp(spoilSlope, spoilFlat, smoothstep(0.86, 0.97, n.z));
        c = lerp(c * lines, spoilCol, spoilBlend);
        lines = 1.0;
    } else if (fresh) {
        c = saturate(lerp(c, float3(0.84, 0.70, 0.48), 0.30) * 1.08);   // freshly cut virgin strata
    }
    if (ViewMeta.x >= 1.5 && ViewMeta.x < 2.5) {
        // Crisp 20 m elevation / bedding contours
        float cz = abs(frac(wp.z / 20.0) - 0.5);
        float cMask = smoothstep(0.025, 0.06, cz);
        c *= 0.55 + 0.45 * cMask;
    }
    return c * lines * (0.94 + 0.12 * grain);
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

float4 PSMain(PSIn input) : SV_TARGET
{
    float3 n = normalize(input.Normal);
    int2 cell = int2(floor(input.WorldPos.xy));
    bool fresh = (LoadRaw(cell) & 1u) != 0u;
    float dz = LoadDelta(cell);
    float3 albedo = PitColor(input.WorldPos, n, fresh, dz);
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
    float ndl = saturate(dot(n, normalize(SunDir.xyz)));
    float sh = SampleShadow(input.WorldPos, LightViewProj, ViewMeta.y);
    float3 lit = albedo * (0.36 + 0.74 * ndl * sh);
    float dist = length(input.WorldPos - CamPos.xyz);
    float fog = saturate((dist - SunDir.w * 0.35) / max(100.0, SunDir.w * 0.65));
    float3 sky = float3(0.75, 0.83, 0.90);
    return float4(lerp(lit, sky, fog * 0.85), 1.0);
}
";

        const string MeshHlsl = @"
cbuffer MeshCB : register(b0)
{
    float4x4 WorldViewProj;
    float4x4 World;
    float4x4 LightViewProj;
    float4 SunDir;
    float4 ShadowParams;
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
    float ndl = saturate(dot(n, normalize(SunDir.xyz)));
    float alpha = SunDir.w > 0.01 ? SunDir.w : 1.0;
    float3 col = i.Color;
    // Animate rubber belt deck ribs along transport direction
    if (abs(col.r - 0.10) < 0.02 && abs(col.g - 0.11) < 0.02 && abs(col.b - 0.13) < 0.02) {
        float w = sin((i.WorldPos.x * 0.45 + i.WorldPos.y * 0.45) - ShadowParams.y * 7.5);
        col *= (0.85 + 0.30 * step(0.35, w));
    }
    float sh = alpha > 0.98 ? SampleMeshShadow(i.WorldPos, LightViewProj, ShadowParams.x) : 1.0;
    return float4(col * (0.42 + 0.68 * ndl * sh), alpha);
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

        ID3D11VertexShader _terrainVS, _meshVS, _shadowVS;
        ID3D11PixelShader _terrainPS, _meshPS;
        ID3D11InputLayout _terrainLayout, _meshLayout;
        ID3D11Buffer _terrainCB, _meshCB, _shadowCB;
        ID3D11RasterizerState _rsTerrain, _rsMesh, _rsNoCull, _rsShadow;
        ID3D11Texture2D _shadowTex;
        ID3D11DepthStencilView _shadowDsv;
        ID3D11ShaderResourceView _shadowSrv;
        ID3D11BlendState _blendAlpha;
        ID3D11DepthStencilState _dssNoWrite, _dssNoDepth;
        ID3D11Buffer _ssVB, _ssIB, _secVB, _secIB, _wtVB, _wtIB, _ddVB, _ddIB, _slipVB, _slipIB, _lakeVB, _lakeIB, _subVB, _subIB, _certVB, _certIB;
        int _ssIdx, _secIdx, _wtIdx, _ddIdx, _slipIdx, _lakeIdx, _subIdx, _certIdx;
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
        /// <summary> 3D consolidation subsidence heatmap drape </summary>
        public bool ShowSubsidenceMap;

        ID3D11Buffer _centerVB, _centerIB, _ringIB;
        int _centerIndices, _ringIndices;

        ID3D11Texture2D _heightArray;
        ID3D11ShaderResourceView _heightSRV;
        ID3D11Texture2D _deltaArray;
        ID3D11ShaderResourceView _deltaSRV;
        readonly short[] _deltaBuf = new short[DgmTileStore.TileSize * DgmTileStore.TileSize];

        ID3D11Buffer _underVB, _underIB, _superVB, _superIB, _boomVB, _boomIB, _wheelVB, _wheelIB, _ovVB, _ovIB, _volVB, _volIB;
        int _underIdx, _superIdx, _boomIdx, _wheelIdx, _ovIdx, _volIdx;
        ID3D11Buffer _spUnderVB, _spUnderIB, _spSuperVB, _spSuperIB, _spBoomVB, _spBoomIB, _bswVB, _bswIB, _hopperVB, _hopperIB, _bridgeVB, _bridgeIB, _cableVB, _cableIB;
        int _spUnderIdx, _spSuperIdx, _spBoomIdx, _bswIdx, _hopperIdx, _bridgeIdx, _cableIdx;
        ID3D11Buffer _bvVB, _bvIB, _convVB, _convIB, _partVB, _partIB;
        int _bvIdx, _convIdx, _partIdx;
        Vector3? _bvPos;
        bool _hasActiveFlow;
        float _beltAnimTime;
        public bool ShowHeroExcavator = true;
        List<ExcavatorPose> _autoExcPoses = new List<ExcavatorPose>();
        List<SpreaderPose> _spreaderPoses = new List<SpreaderPose>();
        List<HopperPose> _hopperPoses = new List<HopperPose>();
        List<BridgePose> _bridgePoses = new List<BridgePose>();
        ExcavatorSpec _builtSpec = ExcavatorSpec.Bagger288;

        int _width = 800, _height = 600;
        DgmTileStore _store;

        // camera (metres, Z-up)
        public Vector3 Target = new Vector3(5000, 5000, 50);
        public float OrbitDist = 4500f;
        public float Yaw = 0.85f, Pitch = -0.62f;
        public bool FollowExcavator;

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
        double _lastTime, _fpsTimer;
        int _fpsFrames;
        public int CurrentFps { get; private set; }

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
                    if (_store != null && OnTerrainLeftDown != null && TryPick(x, y, out Vector3 hitDown) && OnTerrainLeftDown(hitDown)) {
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
                        if (wasClick && TryPick(x, y, out Vector3 hit)) OnTerrainClicked?.Invoke(hit);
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
                            if (_dragBtn == 2 || _dragBtn == 1) {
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
                    OrbitDist = Math.Clamp(OrbitDist * MathF.Exp(-delta * 0.001f), 8f, 25000f);
                    handled = true;
                    break;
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
            if (down) _keys.Add(k); else _keys.Remove(k);
            if (down && k == System.Windows.Input.Key.F) FocusExcavator();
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

        public void SetTileStore(DgmTileStore store)
        {
            _store = store;
            UploadHeightArray();
            ExcX = store.WidthMetres * 0.5;
            ExcY = store.HeightMetres * 0.5;
            ExcZ = store.SampleHeight(ExcX, ExcY);
            ExcYaw = 0; ExcSlew = 0; ExcBoomPitch = 0;
            SetPreset("overview");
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
        /// Uploads a precomputed tile height/delta slice prepared on the background simulation thread
        /// without performing any CPU-side delta calculation on the DirectX 11 render thread.
        /// </summary>
        public void UploadPreparedTileSlice(int tileIdx, ushort[] heights, short[] delta, bool hasDelta)
        {
            if (_heightArray == null || heights == null) return;
            _ctx.UpdateSubresource(heights.AsSpan(), _heightArray, (uint)tileIdx, (uint)(DgmTileStore.TileSize * 2), 0);
            if (_deltaArray != null && delta != null && (hasDelta || _deltaTouched.Contains(tileIdx))) {
                _ctx.UpdateSubresource(delta.AsSpan(), _deltaArray, (uint)tileIdx, (uint)(DgmTileStore.TileSize * 2), 0);
                if (hasDelta) _deltaTouched.Add(tileIdx); else _deltaTouched.Remove(tileIdx);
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

        List<ExcavatorPose> _targetAutoExcPoses = new List<ExcavatorPose>();
        List<SpreaderPose> _targetSpreaderPoses = new List<SpreaderPose>();

        public void SetConveyorFlow(bool hasFlow) => _hasActiveFlow = hasFlow;

        public void SetMachinePoses(
            bool showHeroExcavator,
            IReadOnlyList<ExcavatorPose> autoExcavators,
            IReadOnlyList<SpreaderPose> spreaders,
            IReadOnlyList<HopperPose> hoppers,
            IReadOnlyList<BridgePose> bridges)
        {
            ShowHeroExcavator = showHeroExcavator;
            _targetAutoExcPoses = autoExcavators != null ? new List<ExcavatorPose>(autoExcavators) : new List<ExcavatorPose>();
            _targetSpreaderPoses = spreaders != null ? new List<SpreaderPose>(spreaders) : new List<SpreaderPose>();
            if (_autoExcPoses.Count != _targetAutoExcPoses.Count)
                _autoExcPoses = new List<ExcavatorPose>(_targetAutoExcPoses);
            if (_spreaderPoses.Count != _targetSpreaderPoses.Count)
                _spreaderPoses = new List<SpreaderPose>(_targetSpreaderPoses);
            _hopperPoses = hoppers != null ? new List<HopperPose>(hoppers) : new List<HopperPose>();
            _bridgePoses = bridges != null ? new List<BridgePose>(bridges) : new List<BridgePose>();
        }

        void InterpolateMachinePoses(float dt)
        {
            float k = 1f - MathF.Exp(-12f * dt);
            for (int i = 0; i < _autoExcPoses.Count && i < _targetAutoExcPoses.Count; ++i) {
                var c = _autoExcPoses[i];
                var t = _targetAutoExcPoses[i];
                if (Vector2.DistanceSquared(c.Pos, t.Pos) > 1600f) {
                    _autoExcPoses[i] = t;
                    continue;
                }
                Vector2 pos = Vector2.Lerp(c.Pos, t.Pos, k);
                double z = c.Z + (t.Z - c.Z) * k;
                float yaw = WrapAngle(c.Yaw + WrapAngle(t.Yaw - c.Yaw) * k);
                float slew = WrapAngle(c.BoomSlew + WrapAngle(t.BoomSlew - c.BoomSlew) * k);
                float pitch = c.BoomPitch + (t.BoomPitch - c.BoomPitch) * k;
                float spin = c.WheelSpin + dt * (t.IsCutting ? 4.5f : 0.8f);
                _autoExcPoses[i] = new ExcavatorPose(pos, z, yaw, slew, pitch, spin, t.IsCutting);
            }
            for (int i = 0; i < _spreaderPoses.Count && i < _targetSpreaderPoses.Count; ++i) {
                var c = _spreaderPoses[i];
                var t = _targetSpreaderPoses[i];
                if (Vector2.DistanceSquared(c.Pos, t.Pos) > 1600f) {
                    _spreaderPoses[i] = t;
                    continue;
                }
                Vector2 pos = Vector2.Lerp(c.Pos, t.Pos, k);
                double z = c.Z + (t.Z - c.Z) * k;
                float yaw = WrapAngle(c.Yaw + WrapAngle(t.Yaw - c.Yaw) * k);
                float slew = WrapAngle(c.BoomSlew + WrapAngle(t.BoomSlew - c.BoomSlew) * k);
                float pitch = c.BoomPitch + (t.BoomPitch - c.BoomPitch) * k;
                Vector2 bswPos = Vector2.Lerp(c.BswPos, t.BswPos, k);
                double bswZ = c.BswZ + (t.BswZ - c.BswZ) * k;
                float bswHdg = WrapAngle(c.BswHeading + WrapAngle(t.BswHeading - c.BswHeading) * k);
                _spreaderPoses[i] = new SpreaderPose(pos, z, yaw, slew, pitch, bswPos, bswZ, bswHdg);
            }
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

        bool TryPick(int x, int y, out Vector3 hit)
        {
            hit = default;
            if (_store == null) return false;
            Vector3 camPos = Target - LookDir() * OrbitDist;
            GetViewProj(camPos, out Matrix4x4 view, out Matrix4x4 proj);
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

        void GetViewProj(Vector3 camPos, out Matrix4x4 view, out Matrix4x4 proj)
        {
            view = Matrix4x4.CreateLookAt(camPos, Target, Vector3.UnitZ);
            float far = MathF.Max(15000f, OrbitDist * 6f);
            proj = Matrix4x4.CreatePerspectiveFieldOfView(MathF.PI / 3f, (float)_width / _height, MathF.Max(0.5f, OrbitDist * 0.002f), far);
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
            var shVs = Compiler.Compile(ShadowHlsl, "VSMain", "shadow.hlsl", "vs_5_0");
            _shadowVS = _device.CreateVertexShader(shVs.Span);
            _rsTerrain = _device.CreateRasterizerState(new RasterizerDescription(CullMode.None, FillMode.Solid));
            _rsMesh = _device.CreateRasterizerState(new RasterizerDescription(CullMode.Back, FillMode.Solid) { FrontCounterClockwise = true });
            _rsNoCull = _device.CreateRasterizerState(new RasterizerDescription(CullMode.None, FillMode.Solid));
            _rsShadow = _device.CreateRasterizerState(new RasterizerDescription(CullMode.Back, FillMode.Solid) { FrontCounterClockwise = true, DepthBias = 800, SlopeScaledDepthBias = 2.0f });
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
            const int N = 128, H = N / 2, HoleIn = N / 4 + 2, HoleOut = 3 * N / 4 - 2;   // the hole is 2 cells smaller than the finer ring: they overlap, no cracks
            var verts = new Vector2[(N + 1) * (N + 1)];
            for (int y = 0; y <= N; ++y)
                for (int x = 0; x <= N; ++x)
                    verts[y * (N + 1) + x] = new Vector2(x - H, y - H);

            var cIdx = new List<uint>(N * N * 6);
            var rIdx = new List<uint>(N * N * 6);
            for (int y = 0; y < N; ++y) {
                for (int x = 0; x < N; ++x) {
                    uint i00 = (uint)(y * (N + 1) + x);
                    uint i10 = i00 + 1, i01 = i00 + (N + 1), i11 = i01 + 1;
                    cIdx.Add(i00); cIdx.Add(i10); cIdx.Add(i11);
                    cIdx.Add(i00); cIdx.Add(i11); cIdx.Add(i01);
                    if (x >= HoleIn && x < HoleOut && y >= HoleIn && y < HoleOut) continue;
                    rIdx.Add(i00); rIdx.Add(i10); rIdx.Add(i11);
                    rIdx.Add(i00); rIdx.Add(i11); rIdx.Add(i01);
                }
            }
            _centerIndices = cIdx.Count;
            _ringIndices = rIdx.Count;
            _centerVB = _device.CreateBuffer(verts.AsSpan(), BindFlags.VertexBuffer);
            _centerIB = _device.CreateBuffer(cIdx.ToArray().AsSpan(), BindFlags.IndexBuffer);
            _ringIB = _device.CreateBuffer(rIdx.ToArray().AsSpan(), BindFlags.IndexBuffer);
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

            // 1. Spreader Undercarriage (6 wide crawlers, equalizer deck, slewing ring)
            var suv = new List<VertexPNColor>(); var sui = new List<uint>();
            foreach (float x in new[] { -11f, 0f, 11f }) {
                foreach (float ty in new[] { -10f, 10f }) {
                    AddBox(suv, sui, new Vector3(x, ty, 2.0f), new Vector3(13f, 3.4f, 3.2f), dark);
                    AddCylinderPrism(suv, sui, new Vector3(x + 6.5f, ty, 2.0f), Vector3.UnitY, 1.7f, 3.3f, 12, dark);
                    AddCylinderPrism(suv, sui, new Vector3(x - 6.5f, ty, 2.0f), Vector3.UnitY, 1.7f, 3.3f, 12, dark);
                    AddBox(suv, sui, new Vector3(x, ty, 3.7f), new Vector3(14f, 3.2f, 0.45f), steel);
                }
                AddBeam(suv, sui, new Vector3(x, -11.5f, 4.6f), new Vector3(x, 11.5f, 4.6f), 4.4f, 1.8f, steel);
            }
            AddBeam(suv, sui, new Vector3(-11, 0, 5.8f), new Vector3(11, 0, 5.8f), 10f, 2.0f, steel);
            AddCylinderPrism(suv, sui, new Vector3(0, 0, 8.0f), Vector3.UnitZ, 9.5f, 2.4f, 20, dark);
            AddCylinderPrism(suv, sui, new Vector3(0, 0, 9.2f), Vector3.UnitZ, 8.6f, 0.8f, 20, orange);
            _spUnderIdx = sui.Count;
            _spUnderVB = _device.CreateBuffer(suv.ToArray().AsSpan(), BindFlags.VertexBuffer);
            _spUnderIB = _device.CreateBuffer(sui.ToArray().AsSpan(), BindFlags.IndexBuffer);

            // 2. Spreader Superstructure (house, glazed cab, lattice A-frame pylon, counterweight boom)
            var ssv = new List<VertexPNColor>(); var ssi = new List<uint>();
            AddBox(ssv, ssi, new Vector3(-2, 0, 10.5f), new Vector3(32, 22, 2.0f), steel);
            AddBox(ssv, ssi, new Vector3(-1, 0, 15.0f), new Vector3(24, 16, 7.5f), yellow);
            AddBox(ssv, ssi, new Vector3(-1, 8.1f, 15.2f), new Vector3(16, 0.5f, 4.0f), dark);
            AddBox(ssv, ssi, new Vector3(10, 5.5f, 20.5f), new Vector3(7.5f, 6.0f, 5.0f), yellow);
            AddBox(ssv, ssi, new Vector3(13.8f, 5.5f, 21.0f), new Vector3(0.4f, 4.8f, 3.0f), glass);
            AddCylinderPrism(ssv, ssi, new Vector3(0, 0, 12.0f), Vector3.UnitZ, 3.6f, 4.2f, 14, dark);
            var spBaseL = new Vector3(-3, 7.5f, 19f);
            var spBaseR = new Vector3(-3, -7.5f, 19f);
            var spTopL = new Vector3(-1, 4.2f, 48f);
            var spTopR = new Vector3(-1, -4.2f, 48f);
            AddTrussBeam(ssv, ssi, spBaseL, spTopL, 1.8f, 1.8f, 5, 0.85f, 0.45f, lightSteel, steel);
            AddTrussBeam(ssv, ssi, spBaseR, spTopR, 1.8f, 1.8f, 5, 0.85f, 0.45f, lightSteel, steel);
            AddTrussBeam(ssv, ssi, spTopL + new Vector3(0, 1.2f, 0), spTopR + new Vector3(0, -1.2f, 0), 1.4f, 1.4f, 2, 0.8f, 0.45f, orange, lightSteel);
            var scwL = new Vector3(-30, 4.5f, 21f);
            var scwR = new Vector3(-30, -4.5f, 21f);
            AddTrussBeam(ssv, ssi, new Vector3(-8, 4.5f, 17f), scwL, 1.3f, 1.5f, 4, 0.75f, 0.4f, yellow, steel);
            AddTrussBeam(ssv, ssi, new Vector3(-8, -4.5f, 17f), scwR, 1.3f, 1.5f, 4, 0.75f, 0.4f, yellow, steel);
            AddBox(ssv, ssi, new Vector3(-29, 0, 20.5f), new Vector3(14, 12, 8.5f), dark);
            AddBox(ssv, ssi, new Vector3(-28, 0, 25.5f), new Vector3(10, 11, 2.0f), concrete);
            AddRod(ssv, ssi, spTopL, scwL + new Vector3(0, 0, 2f), 0.6f, steel);
            AddRod(ssv, ssi, spTopR, scwR + new Vector3(0, 0, 2f), 0.6f, steel);
            AddCylinderPrism(ssv, ssi, new Vector3(4, 0, 17f), Vector3.UnitY, 1.5f, 7.5f, 12, orange);
            _spSuperIdx = ssi.Count;
            _spSuperVB = _device.CreateBuffer(ssv.ToArray().AsSpan(), BindFlags.VertexBuffer);
            _spSuperIB = _device.CreateBuffer(ssi.ToArray().AsSpan(), BindFlags.IndexBuffer);

            // 3. Spreader 100 m Lattice Discharge Boom (pivoted at (4, 0, 17))
            var sbv = new List<VertexPNColor>(); var sbi = new List<uint>();
            float spLen = (float)SpreaderAgent.BoomLengthM;
            AddTrussBeam(sbv, sbi, Vector3.Zero, new Vector3(spLen, 0, 0), 2.5f, 2.4f, 11, 0.8f, 0.42f, yellow, lightSteel);
            AddBeam(sbv, sbi, new Vector3(0, 0, -0.3f), new Vector3(spLen - 1.5f, 0, -0.3f), 2.4f, 0.55f, belt);
            AddRod(sbv, sbi, new Vector3(2, 3.2f, 0), new Vector3(spLen - 2, 3.2f, 0), 0.30f, orange);
            AddRod(sbv, sbi, new Vector3(2, -3.2f, 0), new Vector3(spLen - 2, -3.2f, 0), 0.30f, orange);
            // Discharge head pulley & dust chute at boom tip (live guy cables drawn in RenderScene)
            AddCylinderPrism(sbv, sbi, new Vector3(spLen, 0, -0.2f), Vector3.UnitY, 1.5f, 3.2f, 12, orange);
            AddBox(sbv, sbi, new Vector3(spLen + 1.0f, 0, -3.0f), new Vector3(3.6f, 3.2f, 5.2f), orange);
            _spBoomIdx = sbi.Count;
            _spBoomVB = _device.CreateBuffer(sbv.ToArray().AsSpan(), BindFlags.VertexBuffer);
            _spBoomIB = _device.CreateBuffer(sbi.ToArray().AsSpan(), BindFlags.IndexBuffer);

            // 4. Bandschleifenwagen (BSW): 4-crawler portal + inclined belt-loop ramp lifting Kippstrossenband to feeder chute
            var bswv = new List<VertexPNColor>(); var bswi = new List<uint>();
            foreach (float cx in new[] { -6f, 6f })
                foreach (float cy in new[] { -4.2f, 4.2f }) {
                    AddBox(bswv, bswi, new Vector3(cx, cy, 1.4f), new Vector3(6.5f, 2.2f, 2.2f), dark);
                    AddCylinderPrism(bswv, bswi, new Vector3(cx + 3.2f, cy, 1.4f), Vector3.UnitY, 1.1f, 2.1f, 10, dark);
                    AddCylinderPrism(bswv, bswi, new Vector3(cx - 3.2f, cy, 1.4f), Vector3.UnitY, 1.1f, 2.1f, 10, dark);
                }
            AddBox(bswv, bswi, new Vector3(0, 0, 3.8f), new Vector3(16, 10.5f, 1.8f), steel);
            AddTrussBeam(bswv, bswi, new Vector3(-9, 0, 3.5f), new Vector3(13, 0, 11.5f), 2.1f, 1.8f, 4, 0.6f, 0.35f, sky, lightSteel);
            AddBeam(bswv, bswi, new Vector3(-9, 0, 3.6f), new Vector3(13, 0, 11.6f), 2.4f, 0.45f, belt);
            AddBox(bswv, bswi, new Vector3(12, 0, 8.8f), new Vector3(4.5f, 4.5f, 5.0f), yellow);
            AddBox(bswv, bswi, new Vector3(3, 5.8f, 6.2f), new Vector3(4.2f, 3.2f, 3.2f), glass);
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
            float dt = MathF.Min(0.05f, (float)(now - _lastTime));
            _lastTime = now;
            _fpsFrames++;
            _fpsTimer += dt;
            if (_fpsTimer >= 0.5) {
                CurrentFps = (int)Math.Round(_fpsFrames / _fpsTimer);
                OnFpsUpdated?.Invoke(CurrentFps);
                _fpsFrames = 0; _fpsTimer = 0;
            }
            UpdateCamera(dt);
            UpdateExcavator(dt);
            InterpolateMachinePoses(dt);
            float sdt = dt * (_driveTcs != null && _driveScale > 0f ? _driveScale : TimeScale);
            _beltAnimTime += dt;
            OnFrameTick?.Invoke(sdt);
            RenderScene();
        }

        void UpdateCamera(float dt)
        {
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
            float zf = _store.SampleHeight(x + c * 12f, y + s * 12f), zb = _store.SampleHeight(x - c * 12f, y - s * 12f);
            float zl = _store.SampleHeight(x - s * 10f, y + c * 10f), zr = _store.SampleHeight(x + s * 10f, y - c * 10f);
            // BWE hydraulic 3-point undercarriage leveling keeps operating tilt within ~3 deg (never tilts into cut face)
            float tp = Math.Clamp(MathF.Atan2(zf - zb, 24f), -0.055f, 0.055f);
            float tr = Math.Clamp(MathF.Atan2(zl - zr, 20f), -0.055f, 0.055f);
            float a = 1f - MathF.Exp(-4f * dt);
            ExcPitch += (tp - ExcPitch) * a;
            ExcRoll += (tr - ExcRoll) * a;
            ExcZ = (zf + zb + zl + zr) * 0.25f;
        }

        void RenderScene()
        {
            if (_ctx == null || _rtv == null) return;

            Vector3 camPos = Target - LookDir() * OrbitDist;
            GetViewProj(camPos, out Matrix4x4 view, out Matrix4x4 proj);
            Matrix4x4 vp = view * proj;
            Vector3 sunDir = Vector3.Normalize(new Vector3(-0.55f, -0.65f, 0.75f));

            float shadowHalf = Math.Clamp(OrbitDist * 0.85f, 260f, 1800f);
            Matrix4x4 lightView = Matrix4x4.CreateLookAt(Target + sunDir * 1200f, Target, Vector3.UnitZ);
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
                Matrix4x4 tilt = Matrix4x4.CreateRotationY(-epitch) * Matrix4x4.CreateRotationX(eroll) * Matrix4x4.CreateRotationZ(eyaw)
                    * Matrix4x4.CreateTranslation((float)ex, (float)ey, (float)ez);
                DrawOpaqueItem(shadowPass, _underVB, _underIB, _underIdx, tilt);
                Matrix4x4 superWorld = Matrix4x4.CreateRotationZ(eslew) * tilt;
                DrawOpaqueItem(shadowPass, _superVB, _superIB, _superIdx, superWorld);
                Matrix4x4 boomWorld = Matrix4x4.CreateRotationY(ebpitch) * Matrix4x4.CreateTranslation(4f, 0f, 30f) * superWorld;
                DrawOpaqueItem(shadowPass, _boomVB, _boomIB, _boomIdx, boomWorld);
                float hubZ = (float)_builtSpec.Wheel / 2f + 1f;
                var relHubLocal = new Vector3((float)_builtSpec.Reach - 4f, 0, hubZ - 30f);
                Vector3 spreaderTopLocal = relHubLocal * 0.76f + new Vector3(0, 0, 8.0f);
                float towerH = (float)_builtSpec.Height;
                DrawCable(shadowPass, Vector3.Transform(new Vector3(-4, 5.0f, towerH), superWorld), Vector3.Transform(spreaderTopLocal + new Vector3(0, 3.0f, 0), boomWorld));
                DrawCable(shadowPass, Vector3.Transform(new Vector3(-4, -5.0f, towerH), superWorld), Vector3.Transform(spreaderTopLocal + new Vector3(0, -3.0f, 0), boomWorld));
                Matrix4x4 wheelWorld = Matrix4x4.CreateRotationY(ewspin) * Matrix4x4.CreateRotationZ(0.08f) * Matrix4x4.CreateRotationX(0.09f)
                    * Matrix4x4.CreateTranslation((float)_builtSpec.Reach - 4f, 0f, hubZ - 30f) * boomWorld;
                DrawOpaqueItem(shadowPass, _wheelVB, _wheelIB, _wheelIdx, wheelWorld);
            }

            void DrawAllMachinesAndConveyors(bool shadowPass)
            {
                if (ShowHeroExcavator)
                    DrawExcavatorAt(shadowPass, ExcX, ExcY, ExcZ, ExcYaw, ExcPitch, ExcRoll, ExcSlew, ExcBoomPitch, ExcWheelSpin);
                foreach (var ep in _autoExcPoses) {
                    float epitch = 0f, eroll = 0f;
                    if (_store != null) {
                        float c = MathF.Cos(ep.Yaw), s = MathF.Sin(ep.Yaw);
                        // Sample inner crawler pad and clamp to BWE hydraulic leveling limit (~3.15 deg)
                        // so adjacent bench cuts never tilt the 13,000 t machine into the pit.
                        float zf = _store.SampleHeight(ep.Pos.X + c * 12f, ep.Pos.Y + s * 12f);
                        float zb = _store.SampleHeight(ep.Pos.X - c * 12f, ep.Pos.Y - s * 12f);
                        float zl = _store.SampleHeight(ep.Pos.X - s * 10f, ep.Pos.Y + c * 10f);
                        float zr = _store.SampleHeight(ep.Pos.X + s * 10f, ep.Pos.Y - c * 10f);
                        epitch = Math.Clamp(MathF.Atan2(zf - zb, 24f), -0.055f, 0.055f);
                        eroll = Math.Clamp(MathF.Atan2(zl - zr, 20f), -0.055f, 0.055f);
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
                        Matrix4x4 spBoom = Matrix4x4.CreateRotationY(sp.BoomPitch) * Matrix4x4.CreateTranslation(4f, 0f, 17f) * spSuper;
                        DrawOpaqueItem(shadowPass, _spBoomVB, _spBoomIB, _spBoomIdx, spBoom);
                        float spLen = (float)SpreaderAgent.BoomLengthM;
                        Vector3 mastTopL = Vector3.Transform(new Vector3(-1, 4.2f, 48f), spSuper);
                        Vector3 mastTopR = Vector3.Transform(new Vector3(-1, -4.2f, 48f), spSuper);
                        DrawCable(shadowPass, mastTopL, Vector3.Transform(new Vector3(spLen * 0.55f, 2.5f, 2.4f), spBoom));
                        DrawCable(shadowPass, mastTopR, Vector3.Transform(new Vector3(spLen * 0.55f, -2.5f, 2.4f), spBoom));
                        DrawCable(shadowPass, mastTopL, Vector3.Transform(new Vector3(spLen * 0.94f, 2.5f, 2.4f), spBoom));
                        DrawCable(shadowPass, mastTopR, Vector3.Transform(new Vector3(spLen * 0.94f, -2.5f, 2.4f), spBoom));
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
                _ctx.VSSetShaderResource(0, _heightSRV);
                _ctx.PSSetShaderResource(0, _heightSRV);
                if (_deltaSRV != null) _ctx.PSSetShaderResource(2, _deltaSRV);

                float maxExtent = (float)Math.Max(_store.WidthMetres, _store.HeightMetres);
                var steps = new List<float> { 1f };
                float st = 1f;
                while (64f * st < maxExtent && steps.Count < 12) { st *= 2f; steps.Add(st); }

                for (int li = steps.Count - 1; li >= 0; --li) {
                    float step = steps[li];
                    float snapX = MathF.Round(Target.X / step) * step;
                    float snapY = MathF.Round(Target.Y / step) * step;
                    var cb = new TerrainCB {
                        ViewProj = Matrix4x4.Transpose(vp),
                        LightViewProj = Matrix4x4.Transpose(lightVP),
                        CamPos = new Vector4(camPos, (float)_store.ZMin),
                        RingOrigin = new Vector4(snapX, snapY, step, (float)_store.ZMax),
                        TileMeta = new Vector4(_store.TilesX, _store.TilesY, DgmTileStore.TileSize, (float)_store.ZRef),
                        SunDir = new Vector4(sunDir, (float)_store.WidthMetres * 1.4f),
                        GeoDip = new Vector4((float)DgmTileStore.DipSlopeX, (float)DgmTileStore.DipSlopeY, (float)(_store.WidthMetres * 0.5), (float)(_store.HeightMetres * 0.5)),
                        ViewMeta = new Vector4(ViewMode, shadowStrength, 0, 0)
                    };
                    _ctx.UpdateSubresource(cb, _terrainCB);
                    _ctx.IASetVertexBuffer(0, _centerVB, (uint)Marshal.SizeOf<Vector2>());
                    if (li == 0) {
                        _ctx.IASetIndexBuffer(_centerIB, Format.R32_UInt, 0);
                        _ctx.DrawIndexed((uint)_centerIndices, 0, 0);
                    } else {
                        _ctx.IASetIndexBuffer(_ringIB, Format.R32_UInt, 0);
                        _ctx.DrawIndexed((uint)_ringIndices, 0, 0);
                    }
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

            if (ShowSubsurface) DrawTranslucentSurface(_ssVB, _ssIB, _ssIdx, 0.22f, true);
            if (ShowSection) DrawTranslucentSurface(_secVB, _secIB, _secIdx, 0.85f, true);
            if (ShowWaterTable) DrawTranslucentSurface(_wtVB, _wtIB, _wtIdx, 0.36f, true);
            if (ShowSlipSurface) DrawTranslucentSurface(_slipVB, _slipIB, _slipIdx, 0.72f, true);
            if (ShowCertifiedSlope) DrawTranslucentSurface(_certVB, _certIB, _certIdx, 0.78f, true);
            if (ShowDrawdownMap) DrawTranslucentSurface(_ddVB, _ddIB, _ddIdx, 0.52f, false);
            if (ShowSubsidenceMap) DrawTranslucentSurface(_subVB, _subIB, _subIdx, 0.48f, false);
            if (ShowPitLake) DrawTranslucentSurface(_lakeVB, _lakeIB, _lakeIdx, 0.65f, false);

            DrawAllMachinesAndConveyors(shadowPass: false);
            UpdateAndDrawParticles(vp, lightVP, sunDir);

            if (_ovVB != null && _ovIdx > 0) DrawMesh(_ovVB, _ovIB, _ovIdx, Matrix4x4.Identity, vp, lightVP, sunDir, shadowStrength);
            if (_volVB != null && _volIdx > 0 && VolumeOverlayAlpha > 0.005f) {
                _ctx.OMSetBlendState(_blendAlpha);
                _ctx.OMSetDepthStencilState(_dssNoWrite);
                _ctx.RSSetState(_rsMesh); // front-face cull avoids double-layering closed volume shells
                DrawMesh(_volVB, _volIB, _volIdx, Matrix4x4.Identity, vp, lightVP, sunDir, 0f, VolumeOverlayAlpha);
                _ctx.OMSetBlendState(null);
                _ctx.OMSetDepthStencilState(null);
            }

            _ctx.PSSetShaderResource(1, null);
            _swapChain.Present(1, PresentFlags.None);
        }

        void UpdateAndDrawParticles(Matrix4x4 vp, Matrix4x4 lightVP, Vector3 sunDir)
        {
            var pv = new List<VertexPNColor>();
            var pi = new List<uint>();

            void EmitWheelDust(double ex, double ey, double ez, float yaw, float slew, float pitch)
            {
                float a = yaw + slew;
                float dx = (float)_builtSpec.Reach - 4f;
                float dz = (float)_builtSpec.Wheel * 0.5f + 1f - 30f;
                float horiz = 4f + dx * MathF.Cos(pitch) + dz * MathF.Sin(pitch);
                float wx = (float)ex + MathF.Cos(a) * horiz;
                float wy = (float)ey + MathF.Sin(a) * horiz;
                float wz = (float)ez + 30f - dx * MathF.Sin(pitch) + dz * MathF.Cos(pitch) - (float)_builtSpec.Wheel * 0.25f;
                for (int k = 0; k < 8; ++k) {
                    float ph = (_beltAnimTime * 2.2f + k * 0.37f) % 1f;
                    float ang = k * 0.9f + _beltAnimTime;
                    var pos = new Vector3(wx + MathF.Cos(ang) * (3f + ph * 6f), wy + MathF.Sin(ang) * (3f + ph * 6f), wz - ph * 10f + MathF.Sin(ph * MathF.PI) * 3f);
                    var col = k % 3 == 0 ? new Vector3(0.18f, 0.16f, 0.14f) : new Vector3(0.84f, 0.68f, 0.40f);
                    AddBox(pv, pi, pos, new Vector3(2.2f, 2.2f, 2.2f), col);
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
                    for (int k = 0; k < 10; ++k) {
                        float ph = (_beltAnimTime * 1.4f + k * 0.1f) % 1f;
                        float spread = ph * 5.5f;
                        float ang = k * 1.1f;
                        var pos = new Vector3(tx + MathF.Cos(a) * ph * 10f + MathF.Cos(ang) * spread,
                            ty + MathF.Sin(a) * ph * 10f + MathF.Sin(ang) * spread,
                            tipZ - ph * ph * drop);
                        AddBox(pv, pi, pos, new Vector3(2.8f, 2.8f, 2.8f), new Vector3(0.82f, 0.66f, 0.36f));
                    }
                }
            }

            if (pi.Count == 0) return;
            _partVB?.Dispose(); _partIB?.Dispose();
            _partIdx = pi.Count;
            _partVB = _device.CreateBuffer(pv.ToArray().AsSpan(), BindFlags.VertexBuffer);
            _partIB = _device.CreateBuffer(pi.ToArray().AsSpan(), BindFlags.IndexBuffer);
            DrawMesh(_partVB, _partIB, _partIdx, Matrix4x4.Identity, vp, lightVP, sunDir, 0f);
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
                ShadowParams = new Vector4(shadowStrength, _beltAnimTime, 0f, 0f)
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
            _heightSRV?.Dispose(); _heightArray?.Dispose(); _deltaSRV?.Dispose(); _deltaArray?.Dispose();
            _underVB?.Dispose(); _underIB?.Dispose(); _superVB?.Dispose(); _superIB?.Dispose();
            _boomVB?.Dispose(); _boomIB?.Dispose(); _wheelVB?.Dispose(); _wheelIB?.Dispose();
            _spUnderVB?.Dispose(); _spUnderIB?.Dispose(); _spSuperVB?.Dispose(); _spSuperIB?.Dispose();
            _spBoomVB?.Dispose(); _spBoomIB?.Dispose(); _bswVB?.Dispose(); _bswIB?.Dispose();
            _hopperVB?.Dispose(); _hopperIB?.Dispose(); _bridgeVB?.Dispose(); _bridgeIB?.Dispose(); _cableVB?.Dispose(); _cableIB?.Dispose();
            _bvVB?.Dispose(); _bvIB?.Dispose(); _convVB?.Dispose(); _convIB?.Dispose(); _partVB?.Dispose(); _partIB?.Dispose();
            _ovVB?.Dispose(); _ovIB?.Dispose(); _volVB?.Dispose(); _volIB?.Dispose();
            _centerVB?.Dispose(); _centerIB?.Dispose(); _ringIB?.Dispose();
            _terrainCB?.Dispose(); _meshCB?.Dispose(); _shadowCB?.Dispose();
            _rsTerrain?.Dispose(); _rsMesh?.Dispose(); _rsNoCull?.Dispose(); _rsShadow?.Dispose();
            _shadowSrv?.Dispose(); _shadowDsv?.Dispose(); _shadowTex?.Dispose(); _shadowVS?.Dispose();
            _blendAlpha?.Dispose(); _dssNoWrite?.Dispose(); _dssNoDepth?.Dispose();
            _ssVB?.Dispose(); _ssIB?.Dispose(); _secVB?.Dispose(); _secIB?.Dispose(); _wtVB?.Dispose(); _wtIB?.Dispose();
            _ddVB?.Dispose(); _ddIB?.Dispose(); _slipVB?.Dispose(); _slipIB?.Dispose(); _certVB?.Dispose(); _certIB?.Dispose();
            _lakeVB?.Dispose(); _lakeIB?.Dispose(); _subVB?.Dispose(); _subIB?.Dispose();
            _terrainLayout?.Dispose(); _meshLayout?.Dispose();
            _terrainVS?.Dispose(); _terrainPS?.Dispose(); _meshVS?.Dispose(); _meshPS?.Dispose();
            _rtv?.Dispose(); _dsv?.Dispose(); _depthTex?.Dispose();
            _swapChain?.Dispose(); _ctx?.Dispose(); _device?.Dispose();
        }

        [DllImport("user32.dll", SetLastError = true)]
        static extern IntPtr CreateWindowEx(int exStyle, string cls, string name, int style, int x, int y, int w, int h, IntPtr parent, IntPtr menu, IntPtr inst, IntPtr param);
        [DllImport("user32.dll")] static extern bool DestroyWindow(IntPtr hwnd);
        [DllImport("user32.dll")] static extern IntPtr SetCapture(IntPtr hwnd);
        [DllImport("user32.dll")] static extern bool ReleaseCapture();
        [DllImport("user32.dll")] static extern IntPtr SetFocus(IntPtr hwnd);
    }
}


