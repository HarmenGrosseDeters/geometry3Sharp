using System.Globalization;
using Cleavestone.Core.Geometry;
using Godot;

namespace Cleavestone.Godot.Scripts;

public static class ProceduralMaterials
{
    private const string NoiseHelpersGlsl = @"
float hash2(vec2 p) {
    return fract(sin(dot(p, vec2(127.1, 311.7))) * 43758.5453123);
}

float vnoise2(vec2 p) {
    vec2 i = floor(p);
    vec2 f = fract(p);
    vec2 u = f * f * (3.0 - 2.0 * f);
    float a = hash2(i);
    float b = hash2(i + vec2(1.0, 0.0));
    float c = hash2(i + vec2(0.0, 1.0));
    float d = hash2(i + vec2(1.0, 1.0));
    return mix(mix(a, b, u.x), mix(c, d, u.x), u.y);
}

float fbm2(vec2 p) {
    float sum = 0.0;
    float amp = 0.5;
    for (int i = 0; i < 4; i++) {
        sum += amp * vnoise2(p);
        p = p * 2.03 + vec2(17.1, 31.7);
        amp *= 0.5;
    }
    return sum;
}

float triplanarFbm(vec3 p, vec3 n) {
    vec3 w = abs(n);
    w = max(w, vec3(0.001));
    w /= (w.x + w.y + w.z);
    float xy = fbm2(p.xy);
    float xz = fbm2(p.xz);
    float yz = fbm2(p.yz);
    return xy * w.z + xz * w.y + yz * w.x;
}
";

    public static Material CreateTerrainMaterial(MaterialKind kind)
    {
        if (kind == MaterialKind.Water)
        {
            var shader = new Shader
            {
                Code = @"
shader_type spatial;
render_mode blend_mix, depth_draw_never, cull_back;
uniform float u_water_level = -0.15;
uniform float u_cutaway_max_y = 999.0;
uniform sampler2D u_depth_tex : hint_depth_texture, filter_linear_mipmap;
uniform sampler2D u_screen_tex : hint_screen_texture, filter_linear_mipmap;
varying vec3 wpos;
varying vec3 wnorm;
varying float vao;
" + NoiseHelpersGlsl + @"
void vertex() {
    vec3 wp = (MODEL_MATRIX * vec4(VERTEX, 1.0)).xyz;
    vec3 wn = normalize((MODEL_MATRIX * vec4(NORMAL, 0.0)).xyz);
    if (wn.y > 0.65) {
        float w = sin(wp.x * 2.1 + TIME * 2.0) * cos(wp.z * 1.9 - TIME * 1.55) * 0.022;
        VERTEX.y += w;
        wp.y += w;
    }
    wpos = wp;
    wnorm = wn;
    vao = clamp(COLOR.r, 0.60, 1.0);
}

void fragment() {
    if (wpos.y > u_cutaway_max_y) discard;

    vec2 uv1 = wpos.xz * 1.15 + vec2(TIME * 0.14, -TIME * 0.11);
    vec2 uv2 = wpos.xz * 2.35 + vec2(-TIME * 0.18, TIME * 0.16);
    float h1 = fbm2(uv1);
    float h2 = fbm2(uv2);
    float dhx = (fbm2(uv1 + vec2(0.06, 0.0)) - h1) + (fbm2(uv2 + vec2(0.06, 0.0)) - h2) * 0.7;
    float dhz = (fbm2(uv1 + vec2(0.0, 0.06)) - h1) + (fbm2(uv2 + vec2(0.0, 0.06)) - h2) * 0.7;

    vec3 n_world = wnorm.y > 0.45
        ? normalize(wnorm + vec3(-dhx * 1.45, 0.0, -dhz * 1.45))
        : wnorm;
    NORMAL = normalize((VIEW_MATRIX * vec4(n_world, 0.0)).xyz);

    // Depth-based Beer-Lambert absorption & screen-space refraction (Forward+ / Vulkan)
    float raw_depth = textureLod(u_depth_tex, SCREEN_UV, 0.0).r;
    vec4 scene_view = INV_PROJECTION_MATRIX * vec4(SCREEN_UV * 2.0 - 1.0, raw_depth, 1.0);
    scene_view.xyz /= max(0.0001, abs(scene_view.w)) * sign(scene_view.w);
    vec4 frag_view = INV_PROJECTION_MATRIX * vec4(SCREEN_UV * 2.0 - 1.0, FRAGCOORD.z, 1.0);
    frag_view.xyz /= max(0.0001, abs(frag_view.w)) * sign(frag_view.w);
    float water_depth = clamp(frag_view.z - scene_view.z, 0.02, 8.0);

    vec2 refr_uv = clamp(SCREEN_UV + vec2(-dhx, -dhz) * 0.024 * clamp(water_depth, 0.0, 1.4), vec2(0.002), vec2(0.998));
    vec3 under_col = textureLod(u_screen_tex, refr_uv, 0.0).rgb;

    float ndotv = clamp(dot(NORMAL, VIEW), 0.0, 1.0);
    float fresnel = pow(1.0 - ndotv, 4.0);

    // Underwater turquoise caustics & shoreline foam
    float c1 = vnoise2(wpos.xz * 3.8 + vec2(TIME * 0.45, TIME * 0.30));
    float c2 = vnoise2(wpos.xz * 4.4 - vec2(TIME * 0.35, TIME * 0.52));
    float caustics = smoothstep(0.62, 0.92, 1.0 - abs(c1 - c2) * 2.4);

    vec3 deep = vec3(0.03, 0.22, 0.40);
    vec3 shallow = vec3(0.10, 0.52, 0.66);
    float absorb = exp(-water_depth * 0.72);
    vec3 water_tint = mix(deep, shallow, clamp(absorb * 0.85 + h1 * 0.22, 0.0, 1.0));
    vec3 refracted = mix(water_tint, under_col * vec3(0.72, 0.90, 0.96), absorb * 0.62);
    refracted += vec3(0.10, 0.30, 0.34) * caustics * (0.35 + absorb * 0.65);

    vec3 skyReflect = vec3(0.56, 0.82, 0.98);
    vec3 col = mix(refracted, skyReflect, clamp(fresnel * 0.58, 0.0, 0.62));

    // Shoreline contact foam + crest sparkle
    float foamNoise = vnoise2(wpos.xz * 6.0 + vec2(TIME * 0.3, -TIME * 0.2));
    float shoreFoam = (1.0 - smoothstep(0.04, 0.34, water_depth)) * smoothstep(0.35, 0.75, foamNoise + h2 * 0.4);
    float crest = smoothstep(0.70, 0.90, h1 * 0.6 + h2 * 0.5);
    col = mix(col, vec3(0.82, 0.94, 0.98), clamp(shoreFoam * 0.72 + crest * 0.18, 0.0, 0.85));
    col *= mix(0.84, 1.05, vao);

    ALBEDO = col;
    ROUGHNESS = mix(0.05, 0.22, shoreFoam);
    SPECULAR = 0.94;
    ALPHA = mix(0.86, 0.96, clamp(1.0 - absorb * 0.55 + fresnel * 0.35 + shoreFoam * 0.4, 0.0, 1.0));
}
"
            };
            return new ShaderMaterial { Shader = shader };
        }

        if (kind == MaterialKind.Ice)
        {
            var shader = new Shader
            {
                Code = @"
shader_type spatial;
render_mode blend_mix, cull_back;
uniform float u_water_level = -0.15;
uniform float u_cutaway_max_y = 999.0;
varying vec3 wpos;
varying vec3 wnorm;
varying float vao;
varying float vwear;
" + NoiseHelpersGlsl + @"
void vertex() {
    wpos = (MODEL_MATRIX * vec4(VERTEX, 1.0)).xyz;
    wnorm = normalize((MODEL_MATRIX * vec4(NORMAL, 0.0)).xyz);
    vao = clamp(COLOR.r, 0.50, 1.0);
    vwear = clamp(COLOR.g, 0.0, 1.0);
}

void fragment() {
    if (wpos.y > u_cutaway_max_y) discard;
    float n1 = triplanarFbm(wpos * 2.6, wnorm);
    float n2 = triplanarFbm(wpos * 6.5 + vec3(5.2, 1.7, 8.4), wnorm);
    float crack = smoothstep(0.03, 0.14, abs(n1 - 0.5));
    vec3 bump = vec3(n1 - 0.5, 0.0, n2 - 0.5) * 0.25;
    vec3 n_world = normalize(wnorm + bump);
    NORMAL = normalize((VIEW_MATRIX * vec4(n_world, 0.0)).xyz);

    float ndotv = clamp(dot(NORMAL, VIEW), 0.0, 1.0);
    float fresnel = pow(1.0 - ndotv, 3.2);

    vec3 coreBlue = vec3(0.24, 0.56, 0.82);
    vec3 frostWhite = vec3(0.64, 0.86, 0.97);
    vec3 col = mix(coreBlue, frostWhite, clamp((1.0 - crack) * 0.52 + n2 * 0.36 + fresnel * 0.42 + vwear * 0.24, 0.0, 1.0));
    col *= mix(0.70, 1.00, vao);

    ALBEDO = col;
    EMISSION = vec3(0.03, 0.10, 0.18) * (0.40 + fresnel * 0.65);
    ROUGHNESS = mix(0.08, 0.28, 1.0 - crack);
    SPECULAR = 0.85;
    ALPHA = 0.90;
}
"
            };
            return new ShaderMaterial { Shader = shader };
        }

        string fragBody = kind switch
        {
            MaterialKind.Earth => @"
    float detail = triplanarFbm(wpos * 1.9, wnorm);
    float fine = triplanarFbm(wpos * 6.2 + vec3(9.1, 3.4, 2.7), wnorm);
    float gx = fbm2(wpos.xz * 2.1 + vec2(0.05, 0.0)) - fbm2(wpos.xz * 2.1 - vec2(0.05, 0.0));
    float gz = fbm2(wpos.xz * 2.1 + vec2(0.0, 0.05)) - fbm2(wpos.xz * 2.1 - vec2(0.0, 0.05));
    float strataNoise = fbm2(vec2(wpos.x * 0.6 + wpos.z * 0.5, wpos.y * 2.4));
    float strata = sin(wpos.y * 5.8 + strataNoise * 3.4) * 0.5 + 0.5;

    float upSlope = smoothstep(0.62, 0.90, wnorm.y);
    float dryMask = smoothstep(u_water_level + 0.04, u_water_level + 0.28, wpos.y);
    float grassAmount = upSlope * dryMask * smoothstep(0.28, 0.62, detail * 0.72 + fine * 0.38);

    // Rich highland meadow palette vs warm layered earth cliff strata
    vec3 grassRich = mix(vec3(0.16, 0.34, 0.13), vec3(0.28, 0.41, 0.17), fine);
    vec3 cliffSoil = mix(vec3(0.36, 0.25, 0.16), vec3(0.50, 0.36, 0.23), strata * 0.65 + detail * 0.35);
    cliffSoil = mix(cliffSoil, vec3(0.42, 0.30, 0.20), fine * 0.45);

    vec3 n_world = normalize(wnorm + vec3(-gx, (strata - 0.5) * 0.18, -gz) * 0.45);
    NORMAL = normalize((VIEW_MATRIX * vec4(n_world, 0.0)).xyz);

    vec3 col = mix(cliffSoil, grassRich, grassAmount);

    // Wet muddy bank darkening below/near waterline
    float wetBand = 1.0 - smoothstep(u_water_level - 0.10, u_water_level + 0.16, wpos.y);
    col = mix(col, col * vec3(0.42, 0.44, 0.46), wetBand * 0.82);

    // Baked vertex AO + convex cliff rim catchlight
    col *= mix(0.54, 1.04, vao);
    col += vec3(0.08, 0.07, 0.04) * vwear * dryMask;

    ALBEDO = col;
    ROUGHNESS = mix(mix(0.88, 0.94, grassAmount), 0.26, wetBand);
    SPECULAR = mix(0.32, 0.65, wetBand);
",
            MaterialKind.Stone => @"
    // Ashlar block walls & flagstone pavers with carved mortar lines
    float brickRow = floor(wpos.y * 2.0);
    float rowOff = mod(brickRow, 2.0) * 0.5;
    float sx = abs(fract(wpos.x * 1.0 + rowOff) - 0.5);
    float sy = abs(fract(wpos.y * 2.0) - 0.5);
    float sz = abs(fract(wpos.z * 1.0 + rowOff) - 0.5);

    float tileX = abs(fract(wpos.x * 1.0) - 0.5);
    float tileZ = abs(fract(wpos.z * 1.0) - 0.5);
    float seamDist = mix(min(sy, min(sx, sz)), min(tileX, tileZ), smoothstep(0.65, 0.92, abs(wnorm.y)));
    float mortar = smoothstep(0.025, 0.068, seamDist);

    float blockHash = hash2(floor(vec2(wpos.x + wpos.y * 1.7, wpos.z + wpos.y * 2.3)));
    float grain = triplanarFbm(wpos * 4.5, wnorm);
    float moss = smoothstep(0.75, 0.95, wnorm.y) * smoothstep(0.56, 0.78, triplanarFbm(wpos * 1.4, wnorm)) * smoothstep(u_water_level + 0.25, u_water_level + 0.70, wpos.y);

    float bumpX = vnoise2(wpos.xz * 7.0 + vec2(0.04, 0.0)) - vnoise2(wpos.xz * 7.0 - vec2(0.04, 0.0));
    float bumpZ = vnoise2(wpos.xz * 7.0 + vec2(0.0, 0.04)) - vnoise2(wpos.xz * 7.0 - vec2(0.0, 0.04));
    vec3 n_world = normalize(wnorm + vec3(-bumpX, (1.0 - mortar) * 0.25, -bumpZ) * 0.42);
    NORMAL = normalize((VIEW_MATRIX * vec4(n_world, 0.0)).xyz);

    vec3 mortarCol = vec3(0.19, 0.22, 0.26);
    vec3 stoneLight = mix(vec3(0.36, 0.40, 0.46), vec3(0.50, 0.54, 0.59), clamp(grain * 0.75 + blockHash * 0.30, 0.0, 1.0));
    vec3 col = mix(mortarCol, stoneLight, mortar);
    col = mix(col, vec3(0.28, 0.38, 0.22), moss * 0.55);

    float wetBand = 1.0 - smoothstep(u_water_level - 0.08, u_water_level + 0.14, wpos.y);
    col = mix(col, col * vec3(0.48, 0.52, 0.56), wetBand * 0.78);

    col *= mix(0.55, 1.05, vao);
    col += vec3(0.10, 0.10, 0.09) * vwear * mortar;

    ALBEDO = col;
    ROUGHNESS = mix(mix(0.68, 0.90, 1.0 - grain * 0.4), 0.25, wetBand);
    SPECULAR = 0.50;
",
            MaterialKind.Wood => @"
    // Cedar planks running along X with carved bevel seams & wood rings
    float plankId = floor(wpos.z * 4.0);
    float plankRand = hash2(vec2(plankId, floor(wpos.y * 2.0)));
    float seamZ = smoothstep(0.025, 0.065, abs(fract(wpos.z * 4.0) - 0.5));
    float seamX = smoothstep(0.015, 0.045, abs(fract(wpos.x * 0.5 + plankId * 0.37) - 0.5));
    float plankMask = min(seamZ, seamX);

    float fiber = fbm2(vec2(wpos.x * 2.2 + plankRand * 5.0, wpos.z * 16.0));
    float rings = sin(wpos.z * 26.0 + fiber * 5.2 + plankRand * 6.28) * 0.5 + 0.5;

    float dGrain = fbm2(vec2(wpos.x * 2.2, wpos.z * 16.0 + 0.03)) - fiber;
    vec3 n_world = normalize(wnorm + vec3(0.0, (1.0 - plankMask) * 0.32, -dGrain * 0.45));
    NORMAL = normalize((VIEW_MATRIX * vec4(n_world, 0.0)).xyz);

    vec3 darkWood = vec3(0.32, 0.19, 0.09);
    vec3 warmCedar = mix(vec3(0.56, 0.34, 0.16), vec3(0.70, 0.46, 0.23), rings * 0.6 + plankRand * 0.35);
    vec3 col = mix(darkWood, warmCedar, plankMask);

    float wetBand = 1.0 - smoothstep(u_water_level - 0.08, u_water_level + 0.15, wpos.y);
    col = mix(col, col * vec3(0.52, 0.50, 0.48), wetBand * 0.72);
    col *= mix(0.56, 1.05, vao);
    col += vec3(0.08, 0.05, 0.02) * vwear;

    ALBEDO = col;
    ROUGHNESS = mix(0.68, 0.24, wetBand);
    SPECULAR = 0.45;
",
            MaterialKind.Bedrock => @"
    // Dark volcanic columnar basalt with fractured mineral veins
    float colNoise = triplanarFbm(wpos * 1.4, wnorm);
    float ridge = abs(fract(wpos.x * 0.8 + wpos.z * 0.7 + colNoise * 0.9) - 0.5);
    float hexBand = smoothstep(0.04, 0.18, ridge);
    float detail = triplanarFbm(wpos * 5.5, wnorm);

    vec3 n_world = normalize(wnorm + vec3(colNoise - 0.5, (detail - 0.5) * 0.4, (hexBand - 0.5)) * 0.35);
    NORMAL = normalize((VIEW_MATRIX * vec4(n_world, 0.0)).xyz);

    vec3 basalt = mix(vec3(0.11, 0.13, 0.16), vec3(0.22, 0.25, 0.30), hexBand * 0.65 + detail * 0.35);
    basalt *= mix(0.55, 1.04, vao);
    basalt += vec3(0.06, 0.07, 0.09) * vwear;

    ALBEDO = basalt;
    METALLIC = 0.18;
    ROUGHNESS = mix(0.76, 0.52, hexBand);
    SPECULAR = 0.55;
",
            _ => "ALBEDO = vec3(0.55); ROUGHNESS = 0.8;"
        };

        var solidShader = new Shader
        {
            Code = $@"
shader_type spatial;
render_mode cull_back, depth_draw_opaque;
uniform float u_water_level = -0.15;
uniform float u_cutaway_max_y = 999.0;
varying vec3 wpos;
varying vec3 wnorm;
varying float vao;
varying float vwear;
{NoiseHelpersGlsl}
void vertex() {{
    wpos = (MODEL_MATRIX * vec4(VERTEX, 1.0)).xyz;
    wnorm = normalize((MODEL_MATRIX * vec4(NORMAL, 0.0)).xyz);
    vao = clamp(COLOR.r, 0.48, 1.0);
    vwear = clamp(COLOR.g, 0.0, 1.0);
}}
void fragment() {{
    if (wpos.y > u_cutaway_max_y) discard;
{fragBody}
    float cutBand = smoothstep(u_cutaway_max_y - 0.14, u_cutaway_max_y, wpos.y);
    ALBEDO = mix(ALBEDO, vec3(0.95, 0.62, 0.24), cutBand * 0.55);
    EMISSION += vec3(0.45, 0.22, 0.04) * cutBand;
}}
"
        };
        return new ShaderMaterial { Shader = solidShader };
    }

    public static Material CreateFlameMaterial()
    {
        var shader = new Shader
        {
            Code = @"
shader_type spatial;
render_mode blend_add, depth_draw_never, cull_disabled, unshaded;
varying float vheight;
void vertex() {
    vheight = clamp(VERTEX.y + 0.5, 0.0, 1.0);
    vec3 wp = (MODEL_MATRIX * vec4(VERTEX, 1.0)).xyz;
    float sway = sin(TIME * 9.5 + wp.x * 2.0 + wp.z * 2.5) * 0.10 * vheight;
    VERTEX.x += sway;
    VERTEX.z += cos(TIME * 8.2 + wp.z * 2.2) * 0.08 * vheight;
}
void fragment() {
    float flicker = 0.82 + 0.18 * sin(TIME * 17.0 + vheight * 5.0);
    vec3 core = vec3(1.0, 0.95, 0.62);
    vec3 mid = vec3(1.0, 0.48, 0.08);
    vec3 tip = vec3(0.85, 0.14, 0.02);
    vec3 col = mix(core, mix(mid, tip, smoothstep(0.35, 1.0, vheight)), smoothstep(0.05, 0.55, vheight));
    ALBEDO = col * flicker * 1.45;
    ALPHA = (1.0 - smoothstep(0.55, 1.0, vheight)) * 0.92;
}
"
        };
        return new ShaderMaterial { Shader = shader };
    }

    public static Material CreateWaterfallMaterial()
    {
        var shader = new Shader
        {
            Code = @"
shader_type spatial;
render_mode blend_mix, depth_draw_never, cull_disabled;
varying vec3 lpos;
" + NoiseHelpersGlsl + @"
void vertex() {
    lpos = VERTEX;
}
void fragment() {
    vec2 flowUv = vec2(lpos.x * 2.5 + lpos.z * 2.5, lpos.y * 1.4 + TIME * 4.8);
    float streak = fbm2(flowUv);
    float foam = smoothstep(0.52, 0.82, streak) + smoothstep(-2.7, -1.7, -abs(lpos.y + 2.4)) * 0.4;
    vec3 waterCol = vec3(0.18, 0.78, 0.96);
    vec3 foamCol = vec3(0.88, 0.97, 1.0);
    vec3 col = mix(waterCol, foamCol, clamp(foam * 0.65, 0.0, 1.0));
    ALBEDO = col;
    EMISSION = col * 0.55;
    ROUGHNESS = 0.15;
    ALPHA = clamp(0.62 + foam * 0.25, 0.45, 0.92);
}
"
        };
        return new ShaderMaterial { Shader = shader };
    }

    public static Material CreateSteamMaterial()
    {
        var shader = new Shader
        {
            Code = @"
shader_type spatial;
render_mode blend_mix, depth_draw_never, cull_disabled;
varying vec3 wpos;
varying vec3 wnorm;
" + NoiseHelpersGlsl + @"
void vertex() {
    wpos = (MODEL_MATRIX * vec4(VERTEX, 1.0)).xyz;
    wnorm = normalize((MODEL_MATRIX * vec4(NORMAL, 0.0)).xyz);
}
void fragment() {
    float puff = fbm2(wpos.xz * 1.8 + vec2(TIME * 0.35, -TIME * 0.22));
    float ndotv = abs(dot(NORMAL, VIEW));
    float softEdge = smoothstep(0.08, 0.65, ndotv);
    ALBEDO = mix(vec3(0.76, 0.84, 0.92), vec3(0.95, 0.98, 1.0), puff);
    ROUGHNESS = 0.95;
    ALPHA = clamp(softEdge * (0.28 + puff * 0.32), 0.0, 0.52);
}
"
        };
        return new ShaderMaterial { Shader = shader };
    }

    public static Material CreateScorchOverlayMaterial()
    {
        var shader = new Shader
        {
            Code = @"
shader_type spatial;
render_mode blend_mix, depth_draw_never, cull_disabled;
varying vec3 wpos;
" + NoiseHelpersGlsl + @"
void vertex() {
    wpos = (MODEL_MATRIX * vec4(VERTEX, 1.0)).xyz;
}
void fragment() {
    float n = fbm2(wpos.xz * 3.4);
    float soot = smoothstep(0.24, 0.72, n);
    float ember = smoothstep(0.76, 0.94, n);
    ALBEDO = mix(vec3(0.05, 0.04, 0.04), vec3(0.18, 0.10, 0.06), n);
    EMISSION = vec3(1.0, 0.35, 0.05) * ember * 0.85;
    ROUGHNESS = 0.96;
    ALPHA = mix(0.45, 0.90, soot);
}
"
        };
        return new ShaderMaterial { Shader = shader };
    }

    public static Material CreateFrostOverlayMaterial()
    {
        var shader = new Shader
        {
            Code = @"
shader_type spatial;
render_mode blend_mix, depth_draw_never, cull_disabled;
varying vec3 wpos;
" + NoiseHelpersGlsl + @"
void vertex() {
    wpos = (MODEL_MATRIX * vec4(VERTEX, 1.0)).xyz;
}
void fragment() {
    float n = fbm2(wpos.xz * 4.2);
    float crystal = smoothstep(0.26, 0.74, n);
    vec3 col = mix(vec3(0.62, 0.88, 1.0), vec3(0.92, 0.99, 1.0), crystal);
    ALBEDO = col;
    EMISSION = vec3(0.15, 0.42, 0.62) * crystal * 0.65;
    ROUGHNESS = 0.18;
    ALPHA = mix(0.42, 0.82, crystal);
}
"
        };
        return new ShaderMaterial { Shader = shader };
    }

    public static Material CreateDistantCanyonMaterial(bool snowy = false)
    {
        Color topCol = snowy ? new Color(0.84f, 0.90f, 0.96f) : new Color(0.20f, 0.25f, 0.29f);
        Color cliffCol = snowy ? new Color(0.28f, 0.34f, 0.42f) : new Color(0.16f, 0.18f, 0.22f);
        string vecTop = string.Create(CultureInfo.InvariantCulture, $"vec3({topCol.R:F2}, {topCol.G:F2}, {topCol.B:F2})");
        string vecCliff = string.Create(CultureInfo.InvariantCulture, $"vec3({cliffCol.R:F2}, {cliffCol.G:F2}, {cliffCol.B:F2})");
        var shader = new Shader
        {
            Code = $@"
shader_type spatial;
render_mode cull_back, depth_draw_opaque;
varying vec3 wpos;
varying vec3 wnorm;
{NoiseHelpersGlsl}
void vertex() {{
    wpos = (MODEL_MATRIX * vec4(VERTEX, 1.0)).xyz;
    wnorm = normalize((MODEL_MATRIX * vec4(NORMAL, 0.0)).xyz);
}}
void fragment() {{
    float n = fbm2(wpos.xz * 0.18);
    float up = smoothstep(0.55, 0.85, wnorm.y);
    vec3 t = {vecTop};
    vec3 c = {vecCliff};
    ALBEDO = mix(c, t, up) * (0.85 + 0.28 * n);
    ROUGHNESS = 0.92;
}}
"
        };
        return new ShaderMaterial { Shader = shader };
    }
}
