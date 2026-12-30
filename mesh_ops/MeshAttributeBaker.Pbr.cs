// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
#nullable enable
using System;
using System.Collections.Generic;
using System.Diagnostics.CodeAnalysis;
using g3.CoreMathPort;

namespace g3
{
    /// <summary>
    /// Texture coordinate wrapping mode used when sampling <see cref="BakeTexture"/> payloads (matches glTF 2.0).
    /// Experimental: API may change while #4634 texture transfer matures.
    /// </summary>
    [Experimental("G3EXP007")]
    public enum TextureWrapMode
    {
        /// <summary>Repeat modulo 1 (glTF <c>REPEAT</c>, 10497).</summary>
        Repeat = 0,
        /// <summary>Clamp to edge in <c>[0, 1]</c> (glTF <c>CLAMP_TO_EDGE</c>, 33071).</summary>
        ClampToEdge = 1,
        /// <summary>Mirror-repeat across integer boundaries (glTF <c>MIRRORED_REPEAT</c>, 33648).</summary>
        MirroredRepeat = 2
    }

    /// <summary>
    /// Plain-array RGBA8 source texture input for <see cref="MeshAttributeBaker"/> PBR texture transfer
    /// (zero external dependencies; no image decoding in the core library).
    /// Experimental: API may change while #4634 texture transfer matures.
    /// </summary>
    [Experimental("G3EXP007")]
    public sealed class BakeTexture
    {
        static readonly double[] SrgbToLinearLut = BuildSrgbToLinearLut();

        /// <summary>Image width in pixels (&gt;= 1).</summary>
        public int Width { get; }

        /// <summary>Image height in pixels (&gt;= 1).</summary>
        public int Height { get; }

        /// <summary>Packed RGBA8 pixel bytes (length <c>4 * Width * Height</c>, row-major top-down matching glTF UVs).</summary>
        public byte[] Rgba8 { get; }

        /// <summary>Horizontal wrap mode (U axis).</summary>
        public TextureWrapMode WrapS { get; }

        /// <summary>Vertical wrap mode (V axis).</summary>
        public TextureWrapMode WrapT { get; }

        /// <summary>True when RGB channels are sRGB-encoded (base color, emissive); false for linear maps (metallic/roughness).</summary>
        public bool IsSrgb { get; }

        /// <summary>Creates a validated plain-array RGBA8 texture.</summary>
        public BakeTexture(
            int width,
            int height,
            byte[] rgba8,
            TextureWrapMode wrapS = TextureWrapMode.Repeat,
            TextureWrapMode wrapT = TextureWrapMode.Repeat,
            bool isSrgb = true)
        {
            if (width < 1 || height < 1)
                throw new ArgumentOutOfRangeException(nameof(width), "Texture dimensions must be positive.");
            long px = (long)width * height;
            if (px > int.MaxValue / 4)
                throw new ArgumentOutOfRangeException(nameof(width), "Texture buffer size exceeds Int32 range.");
            if (rgba8 == null)
                throw new ArgumentNullException(nameof(rgba8));
            if (rgba8.Length != (int)(px * 4L))
                throw new ArgumentException("Rgba8 length must equal 4 * Width * Height.", nameof(rgba8));
            if (!IsValidWrap(wrapS) || !IsValidWrap(wrapT))
                throw new ArgumentOutOfRangeException(nameof(wrapS), "Unsupported TextureWrapMode value.");

            Width = width;
            Height = height;
            Rgba8 = rgba8;
            WrapS = wrapS;
            WrapT = wrapT;
            IsSrgb = isSrgb;
        }

        static bool IsValidWrap(TextureWrapMode mode)
        {
            return mode == TextureWrapMode.Repeat
                || mode == TextureWrapMode.ClampToEdge
                || mode == TextureWrapMode.MirroredRepeat;
        }

        internal Vector4d SampleLinear(double u, double v, bool decodeSrgb)
        {
            double su = ApplyWrap(u, WrapS);
            double sv = ApplyWrap(v, WrapT);
            double fx = su * Width - 0.5;
            double fy = sv * Height - 0.5;
            int x0 = MathUtil.FloorToIntSaturating(fx);
            int y0 = MathUtil.FloorToIntSaturating(fy);
            double tx = MathUtil.Clamp(fx - x0, 0.0, 1.0);
            double ty = MathUtil.Clamp(fy - y0, 0.0, 1.0);

            int ix0 = WrapPixel(x0, Width, WrapS);
            int ix1 = WrapPixel(x0 + 1, Width, WrapS);
            int iy0 = WrapPixel(y0, Height, WrapT);
            int iy1 = WrapPixel(y0 + 1, Height, WrapT);

            Vector4d c00 = ReadTexel(ix0, iy0, decodeSrgb);
            Vector4d c10 = ReadTexel(ix1, iy0, decodeSrgb);
            Vector4d c01 = ReadTexel(ix0, iy1, decodeSrgb);
            Vector4d c11 = ReadTexel(ix1, iy1, decodeSrgb);

            Vector4d top = c00 * (1.0 - tx) + c10 * tx;
            Vector4d bot = c01 * (1.0 - tx) + c11 * tx;
            return top * (1.0 - ty) + bot * ty;
        }

        Vector4d ReadTexel(int x, int y, bool decodeSrgb)
        {
            int idx = (y * Width + x) * 4;
            if (decodeSrgb) {
                return new Vector4d(
                    SrgbToLinearLut[Rgba8[idx]],
                    SrgbToLinearLut[Rgba8[idx + 1]],
                    SrgbToLinearLut[Rgba8[idx + 2]],
                    Rgba8[idx + 3] * (1.0 / 255.0));
            }
            return new Vector4d(
                Rgba8[idx] * (1.0 / 255.0),
                Rgba8[idx + 1] * (1.0 / 255.0),
                Rgba8[idx + 2] * (1.0 / 255.0),
                Rgba8[idx + 3] * (1.0 / 255.0));
        }

        static double ApplyWrap(double t, TextureWrapMode mode)
        {
            if (!MathUtil.IsFinite(t))
                return 0.0;
            if (mode == TextureWrapMode.ClampToEdge)
                return MathUtil.Clamp(t, 0.0, 1.0);
            if (mode == TextureWrapMode.MirroredRepeat) {
                double m = t - 2.0 * Math.Floor(t * 0.5);
                return MathUtil.Clamp(m <= 1.0 ? m : 2.0 - m, 0.0, 1.0);
            }
            double r = t - Math.Floor(t);
            return (r < 0.0 || r >= 1.0) ? 0.0 : r;
        }

        static int WrapPixel(int p, int size, TextureWrapMode mode)
        {
            if (mode == TextureWrapMode.ClampToEdge || mode == TextureWrapMode.MirroredRepeat) {
                if (p < 0) return 0;
                if (p >= size) return size - 1;
                return p;
            }
            int m = p % size;
            return m < 0 ? m + size : m;
        }

        static double[] BuildSrgbToLinearLut()
        {
            var lut = new double[256];
            for (int i = 0; i < 256; ++i) {
                double s = i / 255.0;
                lut[i] = s <= 0.04045 ? s / 12.92 : PowDeterministic((s + 0.055) / 1.055, 2.4);
            }
            return lut;
        }

        internal static double PowDeterministic(double x, double exp)
        {
            if (x <= 0.0) return 0.0;
            return CoreMath.Exp(exp * CoreMath.Log(x));
        }

        internal static double LinearToSrgbUnit(double l)
        {
            if (double.IsNaN(l) || l <= 0.0) return 0.0;
            if (l >= 1.0) return 1.0;
            double s = l <= 0.0031308 ? l * 12.92 : 1.055 * PowDeterministic(l, 1.0 / 2.4) - 0.055;
            return double.IsNaN(s) ? 0.0 : MathUtil.Clamp(s, 0.0, 1.0);
        }

        internal static byte LinearToSrgbByte(double l)
        {
            if (double.IsNaN(l) || l <= 0.0) return 0;
            if (l >= 1.0) return 255;
            double s = l <= 0.0031308 ? l * 12.92 : 1.055 * PowDeterministic(l, 1.0 / 2.4) - 0.055;
            if (double.IsNaN(s) || s <= 0.0) return 0;
            if (s >= 1.0) return 255;
            int v = MathUtil.ToIntSaturating(s * 255.0 + 0.5);
            return (byte)(v < 0 ? 0 : (v > 255 ? 255 : v));
        }
    }

    /// <summary>
    /// Per-material PBR metallic-roughness source parameters and plain-array textures for <see cref="MeshAttributeBaker"/>.
    /// Defaults match the glTF 2.0 specification.
    /// Experimental: API may change while #4634 texture transfer matures.
    /// </summary>
    [Experimental("G3EXP007")]
    public sealed class BakeMaterial
    {
        /// <summary>Linear RGBA base color multiplier in <c>[0, 1]</c> (default (1, 1, 1, 1)).</summary>
        public Vector4f BaseColorFactor { get; set; } = Vector4f.One;

        /// <summary>Metallic multiplier in <c>[0, 1]</c> (default 1.0).</summary>
        public float MetallicFactor { get; set; } = 1.0f;

        /// <summary>Roughness multiplier in <c>[0, 1]</c> (default 1.0).</summary>
        public float RoughnessFactor { get; set; } = 1.0f;

        /// <summary>Linear RGB emissive multiplier in <c>[0, 1]</c> (default (0, 0, 0)).</summary>
        public Vector3f EmissiveFactor { get; set; } = Vector3f.Zero;

        /// <summary>Alpha coverage mode (default <see cref="PbrAlphaMode.Opaque"/>).</summary>
        public PbrAlphaMode AlphaMode { get; set; } = PbrAlphaMode.Opaque;

        /// <summary>
        /// Alpha cutoff threshold validated for <see cref="PbrAlphaMode.Mask"/> (finite, non-negative, default 0.5).
        /// Currently validated only and not applied to discard cutout texels during baking.
        /// </summary>
        public float AlphaCutoff { get; set; } = 0.5f;

        /// <summary>Optional base-color texture (sRGB RGB + linear alpha when <see cref="BakeTexture.IsSrgb"/> is true).</summary>
        public BakeTexture? BaseColorTexture { get; set; }

        /// <summary>Optional metallic-roughness texture (sampled linearly: glTF G=roughness, B=metallic).</summary>
        public BakeTexture? MetallicRoughnessTexture { get; set; }

        /// <summary>Optional emissive texture (sRGB RGB when <see cref="BakeTexture.IsSrgb"/> is true).</summary>
        public BakeTexture? EmissiveTexture { get; set; }
    }

    public sealed partial class MeshAttributeBaker
    {
        /// <summary>Upper limit for automatically chosen texture resolution when <see cref="Width"/> or <see cref="Height"/> is <c>0</c>.</summary>
        public const int MaxAutoResolution = 2048;

        const int MinAutoResolution = 64;
        const int MaxAutoDistSamples = 8192;
        // 2^0.25 exact binary-scale rounding threshold so resolution picks stay free of libm Log drift.
        const double AutoResQuarterStep = 1.189207115002721;

        /// <summary>
        /// Experimental (#4634): optional double-precision per-corner UVs for <see cref="HighPoly"/>
        /// (length &gt;= <c>3 * HighPoly.MaxTriangleID</c>), enabling UV seams without splitting vertices.
        /// Source UVs are read top-down (glTF convention); bottom-up sources (e.g. OBJ) produce vertically mirrored textures unless flipped first.
        /// </summary>
        public Vector2d[]? HighPolyCornerUVs { get; set; }

        /// <summary>
        /// Experimental (#4634): source PBR materials used when baking <see cref="BakeChannels.BaseColor"/>,
        /// <see cref="BakeChannels.MetallicRoughness"/>, or <see cref="BakeChannels.Emissive"/>.
        /// </summary>
#pragma warning disable G3EXP007
        public IReadOnlyList<BakeMaterial>? SourceMaterials { get; set; }
#pragma warning restore G3EXP007

        /// <summary>
        /// Experimental (#4634): optional per-triangle index into <see cref="SourceMaterials"/>
        /// (length &gt;= <c>HighPoly.MaxTriangleID</c>; defaults to material <c>0</c> for all triangles when null).
        /// </summary>
        public int[]? HighPolyTriangleMaterialIds { get; set; }

        // Benchmark hook for #4634 Step 3 (rays vs closest-point on identical models); not part of public API.
        internal bool ForceRayMatchForPbr { get; set; } = false;

        /// <summary>Experimental (#4634): baked linear RGBA base color buffer (<c>float[EffectiveWidth * EffectiveHeight * 4]</c>).</summary>
        public float[] BaseColor { get; private set; } = Array.Empty<float>();

        /// <summary>Experimental (#4634): baked linear metallic-roughness buffer (<c>float[EffectiveWidth * EffectiveHeight * 2]</c>, layout <c>(roughness, metallic)</c>).</summary>
        public float[] MetallicRoughness { get; private set; } = Array.Empty<float>();

        /// <summary>Experimental (#4634): baked linear RGB emissive buffer (<c>float[EffectiveWidth * EffectiveHeight * 3]</c>).</summary>
        public float[] Emissive { get; private set; } = Array.Empty<float>();

        /// <summary>Actual output width used by the last <see cref="Compute"/> (equals <see cref="Width"/> when &gt; 0, or the automatic size when <c>0</c>).</summary>
        public int EffectiveWidth { get; private set; }

        /// <summary>Actual output height used by the last <see cref="Compute"/> (equals <see cref="Height"/> when &gt; 0, or the automatic size when <c>0</c>).</summary>
        public int EffectiveHeight { get; private set; }

        /// <summary>Actual gutter dilation pass count used by the last <see cref="Compute"/>.</summary>
        public int EffectiveDilationPixels { get; private set; }

        /// <summary>
        /// Actual PBR match distance limit (or geometric ray limit when no PBR channels are requested)
        /// used by the last <see cref="Compute"/> in input world units.
        /// </summary>
        public double EffectiveMaxMatchDistance { get; private set; }

        /// <summary>
        /// Count-only match distance threshold used by the last <see cref="Compute"/> in input world units.
        /// Equals <see cref="EffectiveMaxMatchDistance"/> unless area-weighted expansion widened the match limit on a moved mesh;
        /// matched texels with hits beyond this distance keep their baked colour but are flagged in <see cref="UncertainMask"/>.
        /// </summary>
        public double EffectiveCertainMatchDistance { get; private set; }

        /// <summary>Rasterization mask (length <c>EffectiveWidth * EffectiveHeight</c>): true for texels inside a low-poly UV triangle.</summary>
        public bool[] RasterizedMask { get; private set; } = Array.Empty<bool>();

        /// <summary>
        /// Uncertain match mask (length <c>EffectiveWidth * EffectiveHeight</c>): true for matched rasterized PBR texels whose
        /// closest-point hit fell beyond <see cref="EffectiveCertainMatchDistance"/> (within <see cref="EffectiveMaxMatchDistance"/>),
        /// or hit a back-facing source triangle while a same-facing triangle exists within <see cref="EffectiveMaxMatchDistance"/>.
        /// Output colour is preserved, and these texels are excluded from <see cref="CoverageMask"/> and <see cref="CoveredTexelCount"/>.
        /// Inverted single-sided sources with no same-facing alternative stay certain; wrong-side hits where the right side lies beyond the match limit are not detected.
        /// </summary>
        public bool[] UncertainMask { get; private set; } = Array.Empty<bool>();

        /// <summary>
        /// Unmatched mask (length <c>EffectiveWidth * EffectiveHeight</c>): true for texels inside a low-poly UV triangle
        /// with no source match within <see cref="EffectiveMaxMatchDistance"/>. Never silently filled by gutter dilation when PBR channels are baked;
        /// geometric-only bakes (without PBR channels) still dilate into all uncovered texels.
        /// </summary>
        public bool[] UnmatchedMask { get; private set; } = Array.Empty<bool>();

        /// <summary>Count of matched rasterized texels flagged in <see cref="UncertainMask"/> (excluded from <see cref="CoveredTexelCount"/>).</summary>
        public int UncertainTexelCount { get; private set; }

        /// <summary>Count of rasterized low-poly texels with no source match within <see cref="EffectiveMaxMatchDistance"/>.</summary>
        public int UnmatchedTexelCount { get; private set; }

        /// <summary>Count of high-poly triangles that were never sampled by any low-poly texel.</summary>
        public int UnhitSourceTriangleCount { get; private set; }

        /// <summary>
        /// Count of high-poly triangles that share exact 3D vertex positions (ignoring winding order) with at least one other
        /// high-poly triangle assigned a different material ID. Non-zero values mean those faces have no unambiguous baked answer.
        /// </summary>
        public int ConflictingMaterialTriangleCount { get; private set; }

        /// <summary>Encodes <see cref="BaseColor"/> (linear RGBA) into sRGB RGB + linear alpha RGBA8 bytes.</summary>
        public byte[] EncodeBaseColorRgba8()
        {
            EnsureChannelReady(BaseColor, BakeChannels.BaseColor);
            int w = EffectiveWidth;
            int h = EffectiveHeight;
            int count = w * h;
            var rgba = new byte[count * 4];
            for (int i = 0; i < count; ++i) {
                int d = 4 * i;
#pragma warning disable G3EXP007
                rgba[d] = BakeTexture.LinearToSrgbByte(BaseColor[d]);
                rgba[d + 1] = BakeTexture.LinearToSrgbByte(BaseColor[d + 1]);
                rgba[d + 2] = BakeTexture.LinearToSrgbByte(BaseColor[d + 2]);
#pragma warning restore G3EXP007
                rgba[d + 3] = FloatToByte01(BaseColor[d + 3]);
            }
            return rgba;
        }

        /// <summary>Encodes <see cref="MetallicRoughness"/> into glTF 2.0 RGBA8 layout (<c>R=0, G=roughness, B=metallic, A=255</c>).</summary>
        public byte[] EncodeMetallicRoughnessRgba8()
        {
            EnsureChannelReady(MetallicRoughness, BakeChannels.MetallicRoughness);
            int count = EffectiveWidth * EffectiveHeight;
            var rgba = new byte[count * 4];
            for (int i = 0; i < count; ++i) {
                int s = 2 * i;
                int d = 4 * i;
                rgba[d] = 0;
                rgba[d + 1] = FloatToByte01(MetallicRoughness[s]);
                rgba[d + 2] = FloatToByte01(MetallicRoughness[s + 1]);
                rgba[d + 3] = 255;
            }
            return rgba;
        }

        /// <summary>Encodes <see cref="Emissive"/> (linear RGB) into sRGB RGB + <c>A=255</c> RGBA8 bytes.</summary>
        public byte[] EncodeEmissiveRgba8()
        {
            EnsureChannelReady(Emissive, BakeChannels.Emissive);
            int count = EffectiveWidth * EffectiveHeight;
            var rgba = new byte[count * 4];
            for (int i = 0; i < count; ++i) {
                int s = 3 * i;
                int d = 4 * i;
#pragma warning disable G3EXP007
                rgba[d] = BakeTexture.LinearToSrgbByte(Emissive[s]);
                rgba[d + 1] = BakeTexture.LinearToSrgbByte(Emissive[s + 1]);
                rgba[d + 2] = BakeTexture.LinearToSrgbByte(Emissive[s + 2]);
#pragma warning restore G3EXP007
                rgba[d + 3] = 255;
            }
            return rgba;
        }

        void ResetPbrState()
        {
            BaseColor = Array.Empty<float>();
            MetallicRoughness = Array.Empty<float>();
            Emissive = Array.Empty<float>();
            EffectiveWidth = 0;
            EffectiveHeight = 0;
            EffectiveDilationPixels = 0;
            EffectiveMaxMatchDistance = 0.0;
            EffectiveCertainMatchDistance = 0.0;
            RasterizedMask = Array.Empty<bool>();
            UncertainMask = Array.Empty<bool>();
            UnmatchedMask = Array.Empty<bool>();
            UncertainTexelCount = 0;
            UnmatchedTexelCount = 0;
            UnhitSourceTriangleCount = 0;
            ConflictingMaterialTriangleCount = 0;
        }

#pragma warning disable G3EXP007
        static string? ValidateSourceMaterials(IReadOnlyList<BakeMaterial>? mats)
        {
            if (mats == null || mats.Count == 0)
                return "SourceMaterials must contain at least one BakeMaterial when baking PBR texture channels.";
            for (int i = 0; i < mats.Count; ++i) {
                BakeMaterial m = mats[i];
                if (m == null)
                    return $"SourceMaterials[{i}] must be non-null.";
                if (!m.BaseColorFactor.IsFinite
                    || m.BaseColorFactor.x < 0.0f || m.BaseColorFactor.x > 1.0f
                    || m.BaseColorFactor.y < 0.0f || m.BaseColorFactor.y > 1.0f
                    || m.BaseColorFactor.z < 0.0f || m.BaseColorFactor.z > 1.0f
                    || m.BaseColorFactor.w < 0.0f || m.BaseColorFactor.w > 1.0f)
                    return $"SourceMaterials[{i}].BaseColorFactor must be finite and in [0, 1].";
                if (!MathUtil.IsFinite(m.MetallicFactor) || m.MetallicFactor < 0.0f || m.MetallicFactor > 1.0f
                    || !MathUtil.IsFinite(m.RoughnessFactor) || m.RoughnessFactor < 0.0f || m.RoughnessFactor > 1.0f)
                    return $"SourceMaterials[{i}] MetallicFactor/RoughnessFactor must be finite and in [0, 1].";
                if (!m.EmissiveFactor.IsFinite
                    || m.EmissiveFactor.x < 0.0f || m.EmissiveFactor.x > 1.0f
                    || m.EmissiveFactor.y < 0.0f || m.EmissiveFactor.y > 1.0f
                    || m.EmissiveFactor.z < 0.0f || m.EmissiveFactor.z > 1.0f)
                    return $"SourceMaterials[{i}].EmissiveFactor must be finite and in [0, 1].";
                if (m.AlphaMode != PbrAlphaMode.Opaque && m.AlphaMode != PbrAlphaMode.Mask && m.AlphaMode != PbrAlphaMode.Blend)
                    return $"SourceMaterials[{i}].AlphaMode is invalid.";
                if (!MathUtil.IsFinite(m.AlphaCutoff) || m.AlphaCutoff < 0.0f)
                    return $"SourceMaterials[{i}].AlphaCutoff must be finite and non-negative.";
            }
            return null;
        }

        static void EvaluateSourceMaterial(
            BakeMaterial mat,
            Vector2d uv,
            bool wantBaseColor,
            bool wantMr,
            bool wantEmissive,
            out Vector4d baseColor,
            out double roughness,
            out double metallic,
            out Vector3d emissive)
        {
            if (wantBaseColor) {
                Vector4d f = new Vector4d(mat.BaseColorFactor.x, mat.BaseColorFactor.y, mat.BaseColorFactor.z, mat.BaseColorFactor.w);
                if (mat.BaseColorTexture != null) {
                    Vector4d tex = mat.BaseColorTexture.SampleLinear(uv.x, uv.y, mat.BaseColorTexture.IsSrgb);
                    f = new Vector4d(tex.x * f.x, tex.y * f.y, tex.z * f.z, tex.w * f.w);
                }
                if (mat.AlphaMode == PbrAlphaMode.Opaque)
                    f.w = 1.0;
                baseColor = f;
            } else {
                baseColor = Vector4d.Zero;
            }

            if (wantMr) {
                roughness = mat.RoughnessFactor;
                metallic = mat.MetallicFactor;
                if (mat.MetallicRoughnessTexture != null) {
                    // glTF 2.0 metallic-roughness maps are always linear: G = roughness, B = metallic.
                    Vector4d mr = mat.MetallicRoughnessTexture.SampleLinear(uv.x, uv.y, decodeSrgb: false);
                    roughness *= mr.y;
                    metallic *= mr.z;
                }
                roughness = MathUtil.Clamp(roughness, 0.0, 1.0);
                metallic = MathUtil.Clamp(metallic, 0.0, 1.0);
            } else {
                roughness = 1.0;
                metallic = 0.0;
            }

            if (wantEmissive) {
                Vector3d ef = new Vector3d(mat.EmissiveFactor.x, mat.EmissiveFactor.y, mat.EmissiveFactor.z);
                if (mat.EmissiveTexture != null) {
                    Vector4d et = mat.EmissiveTexture.SampleLinear(uv.x, uv.y, mat.EmissiveTexture.IsSrgb);
                    ef = new Vector3d(et.x * ef.x, et.y * ef.y, et.z * ef.z);
                }
                emissive = ef;
            } else {
                emissive = Vector3d.Zero;
            }
        }

        struct DensitySample
        {
            public double Rho;
            public double Area;
            public int Tid;
        }

        static int ComputeAutoResolution(
            DMesh3 highWork,
            Vector2d[]? compactHighCornerUvs,
            int[]? compactHighTriMats,
            IReadOnlyList<BakeMaterial> mats,
            DMesh3 lowWork,
            Vector2d[] resolvedLowCornerUvs)
        {
            int cap = Math.Min(MaxAutoResolution, MaxResolution);
            var samples = new List<DensitySample>(Math.Min(highWork.TriangleCount, 16384));
            double totalSampleArea = 0.0;
            int nHigh = highWork.MaxTriangleID;
            for (int tid = 0; tid < nHigh; ++tid) {
                if (!highWork.IsTriangle(tid))
                    continue;
                int matIdx = compactHighTriMats != null ? compactHighTriMats[tid] : 0;
                BakeMaterial mat = mats[matIdx];
                BakeTexture? tex = mat.BaseColorTexture ?? mat.MetallicRoughnessTexture ?? mat.EmissiveTexture;
                if (tex == null)
                    continue;

                Index3i tv = highWork.GetTriangle(tid);
                Vector3d a = highWork.GetVertex(tv.a);
                Vector3d b = highWork.GetVertex(tv.b);
                Vector3d c = highWork.GetVertex(tv.c);
                double a3d = 0.5 * (b - a).Cross(c - a).Length;
                if (!(a3d > 0.0) || !MathUtil.IsFinite(a3d))
                    continue;

                Vector2d u0, u1, u2;
                if (compactHighCornerUvs != null) {
                    int sb = 3 * tid;
                    u0 = compactHighCornerUvs[sb];
                    u1 = compactHighCornerUvs[sb + 1];
                    u2 = compactHighCornerUvs[sb + 2];
                } else if (highWork.HasVertexUVs) {
                    u0 = highWork.GetVertexUV(tv.a);
                    u1 = highWork.GetVertexUV(tv.b);
                    u2 = highWork.GetVertexUV(tv.c);
                } else {
                    continue;
                }

                Vector2d p0 = new Vector2d(u0.x * tex.Width, u0.y * tex.Height);
                Vector2d p1 = new Vector2d(u1.x * tex.Width, u1.y * tex.Height);
                Vector2d p2 = new Vector2d(u2.x * tex.Width, u2.y * tex.Height);
                double aPx = 0.5 * Math.Abs(EdgeFunction(p0, p1, p2));
                if (!(aPx > 0.0) || !MathUtil.IsFinite(aPx))
                    continue;

                double rho = Math.Sqrt(aPx / a3d);
                if (!(rho > 0.0) || !MathUtil.IsFinite(rho))
                    continue;
                samples.Add(new DensitySample { Rho = rho, Area = a3d, Tid = tid });
                totalSampleArea += a3d;
            }

            if (samples.Count == 0 || !(totalSampleArea > 0.0) || !MathUtil.IsFinite(totalSampleArea))
                return 512;

            samples.Sort((x, y) => {
                int cmp = x.Rho.CompareTo(y.Rho);
                return cmp != 0 ? cmp : x.Tid.CompareTo(y.Tid);
            });
            double halfArea = 0.5 * totalSampleArea;
            double acc = 0.0;
            double medianRho = samples[samples.Count - 1].Rho;
            for (int i = 0; i < samples.Count; ++i) {
                acc += samples[i].Area;
                if (acc >= halfArea) {
                    medianRho = samples[i].Rho;
                    break;
                }
            }

            double lowArea = 0.0;
            double uvArea = 0.0;
            int nLow = lowWork.MaxTriangleID;
            for (int tid = 0; tid < nLow; ++tid) {
                if (!lowWork.IsTriangle(tid))
                    continue;
                Index3i tv = lowWork.GetTriangle(tid);
                Vector3d a = lowWork.GetVertex(tv.a);
                Vector3d b = lowWork.GetVertex(tv.b);
                Vector3d c = lowWork.GetVertex(tv.c);
                double a3d = 0.5 * (b - a).Cross(c - a).Length;
                if (a3d > 0.0 && MathUtil.IsFinite(a3d))
                    lowArea += a3d;
                int sb = 3 * tid;
                double auv = 0.5 * Math.Abs(EdgeFunction(resolvedLowCornerUvs[sb], resolvedLowCornerUvs[sb + 1], resolvedLowCornerUvs[sb + 2]));
                if (auv > 0.0 && MathUtil.IsFinite(auv))
                    uvArea += auv;
            }

            if (!(lowArea > 0.0) || !MathUtil.IsFinite(lowArea))
                return 512;
            double cov = MathUtil.Clamp(uvArea, 0.05, 1.0);
            double ideal = medianRho * Math.Sqrt(lowArea / cov);
            if (!(ideal > 0.0) || !MathUtil.IsFinite(ideal))
                return 512;

            int res = MinAutoResolution;
            while (res < cap && res * AutoResQuarterStep < ideal)
                res <<= 1;
            return res;
        }
#pragma warning restore G3EXP007

        struct DistSample
        {
            public double Dist;
            public double Area;
            public int Tid;
        }

        static double ComputeMatchScaleLocal(DMesh3 lowWork, int numLowTris, double workDiag)
        {
            double totalArea = 0.0;
            for (int tid = 0; tid < numLowTris; ++tid) {
                Index3i tv = lowWork.GetTriangle(tid);
                Vector3d v0 = lowWork.GetVertex(tv.a);
                Vector3d v1 = lowWork.GetVertex(tv.b);
                Vector3d v2 = lowWork.GetVertex(tv.c);
                double area = 0.5 * (v1 - v0).Cross(v2 - v0).Length;
                if (area > 0.0 && MathUtil.IsFinite(area))
                    totalArea += area;
            }
            if (!(totalArea > 0.0) || !MathUtil.IsFinite(totalArea))
                return workDiag;
            double areaScale = Math.Sqrt(0.5 * totalArea);
            return (areaScale > 0.0 && MathUtil.IsFinite(areaScale)) ? Math.Min(workDiag, areaScale) : workDiag;
        }

        static double FencedTailLimit(double q75, double q95, double q98, double matchScale)
        {
            double tailRef = Math.Min(q95, 6.0 * q75);
            double continuousRef = Math.Min(q98, 10.0 * q75);
            return Math.Max(2.5 * tailRef, Math.Max(1.5 * continuousRef, 2e-3 * matchScale));
        }

        static double AreaQuantile(DistSample[] sorted, double totalArea, double p)
        {
            double target = totalArea * p;
            double acc = 0.0;
            for (int i = 0; i < sorted.Length; ++i) {
                acc += sorted[i].Area;
                if (acc >= target)
                    return sorted[i].Dist;
            }
            return sorted[sorted.Length - 1].Dist;
        }

        static double ComputeAutoMatchDistanceLocal(
            DMesh3 lowWork,
            int numLowTris,
            DMeshAABBTree3 highTree,
            double matchScale,
            out double certainMatchDistLocal)
        {
            int count = Math.Min(numLowTris, MaxAutoDistSamples);
            var samples = new DistSample[count];
            double totalArea = 0.0;
            for (int i = 0; i < count; ++i) {
                int tid = count == numLowTris ? i : (int)(((long)i * numLowTris) / count);
                Index3i tv = lowWork.GetTriangle(tid);
                Vector3d v0 = lowWork.GetVertex(tv.a);
                Vector3d v1 = lowWork.GetVertex(tv.b);
                Vector3d v2 = lowWork.GetVertex(tv.c);
                Vector3d c = (v0 + v1 + v2) * (1.0 / 3.0);
                double area = 0.5 * (v1 - v0).Cross(v2 - v0).Length;
                if (!(area > 0.0) || !MathUtil.IsFinite(area))
                    area = 0.0;
                int hit = highTree.FindNearestTriangle(c, out double dSqr, matchScale);
                double d = hit != DMesh3.InvalidID ? Math.Sqrt(Math.Max(0.0, dSqr)) : matchScale;
                samples[i] = new DistSample { Dist = d, Area = area, Tid = tid };
                totalArea += area;
            }
            Array.Sort(samples, (x, y) => {
                int cmp = x.Dist.CompareTo(y.Dist);
                return cmp != 0 ? cmp : x.Tid.CompareTo(y.Tid);
            });
            double cntQ75 = samples[(count * 3) / 4].Dist;
            if (cntQ75 < 1e-4 * matchScale) {
                double repairLimit = Math.Max(5.0 * cntQ75, 1e-3 * matchScale);
                certainMatchDistLocal = repairLimit;
                return repairLimit;
            }

            // Gate on count q75 so exact-overlay repairs (AlphaWrap, Solidify, ExactResolve) with large
            // capping triangles stay in the tight repair regime above. Once the bulk of triangles moved
            // (decimation/remeshing), take the max of count-weighted and area-weighted fenced upper tails:
            // count-weighting ignores unchanged flat ground planes, while area-weighting ignores thousands
            // of tiny untouched decorative components. Hits beyond the count-only limit stay coloured but
            // are flagged in UncertainMask so larger decimation errors are never counted silently as matched.
            double cntQ95 = samples[(count * 19) / 20].Dist;
            double cntQ98 = samples[(count * 49) / 50].Dist;
            double cntCandidate = FencedTailLimit(cntQ75, cntQ95, cntQ98, matchScale);
            double candidate = cntCandidate;

            if (totalArea > 0.0 && MathUtil.IsFinite(totalArea)) {
                double areaQ75 = AreaQuantile(samples, totalArea, 0.75);
                if (areaQ75 >= 1e-4 * matchScale) {
                    double areaQ95 = AreaQuantile(samples, totalArea, 0.95);
                    double areaQ98 = AreaQuantile(samples, totalArea, 0.98);
                    candidate = Math.Max(candidate, FencedTailLimit(areaQ75, areaQ95, areaQ98, matchScale));
                }
            }
            certainMatchDistLocal = MathUtil.Clamp(cntCandidate, 1e-4 * matchScale, 0.05 * matchScale);
            return MathUtil.Clamp(candidate, 1e-4 * matchScale, 0.05 * matchScale);
        }

        static double NormZero(double v) => v == 0.0 ? 0.0 : v;

        static int CompareLex(Vector3d a, Vector3d b)
        {
            int c = a.x.CompareTo(b.x);
            if (c != 0) return c;
            c = a.y.CompareTo(b.y);
            if (c != 0) return c;
            return a.z.CompareTo(b.z);
        }

        static (Vector3d, Vector3d, Vector3d) MakeSortedTriKey(DMesh3 mesh, int tid)
        {
            Index3i t = mesh.GetTriangle(tid);
            Vector3d a = mesh.GetVertex(t.a);
            Vector3d b = mesh.GetVertex(t.b);
            Vector3d c = mesh.GetVertex(t.c);
            a = new Vector3d(NormZero(a.x), NormZero(a.y), NormZero(a.z));
            b = new Vector3d(NormZero(b.x), NormZero(b.y), NormZero(b.z));
            c = new Vector3d(NormZero(c.x), NormZero(c.y), NormZero(c.z));
            if (CompareLex(a, b) > 0) (a, b) = (b, a);
            if (CompareLex(b, c) > 0) (b, c) = (c, b);
            if (CompareLex(a, b) > 0) (a, b) = (b, a);
            return (a, b, c);
        }

        static int CountConflictingMaterialTriangles(DMesh3 highWork, int[] compactHighTriMats)
        {
            int n = highWork.MaxTriangleID;
            var firstMat = new Dictionary<(Vector3d, Vector3d, Vector3d), int>(highWork.TriangleCount);
            HashSet<(Vector3d, Vector3d, Vector3d)>? conflicts = null;
            for (int tid = 0; tid < n; ++tid) {
                if (!highWork.IsTriangle(tid))
                    continue;
                var key = MakeSortedTriKey(highWork, tid);
                int mat = compactHighTriMats[tid];
                if (firstMat.TryGetValue(key, out int prev)) {
                    if (prev != mat) {
                        conflicts ??= new HashSet<(Vector3d, Vector3d, Vector3d)>();
                        conflicts.Add(key);
                    }
                } else {
                    firstMat.Add(key, mat);
                }
            }
            if (conflicts == null)
                return 0;
            int count = 0;
            for (int tid = 0; tid < n; ++tid) {
                if (!highWork.IsTriangle(tid))
                    continue;
                if (conflicts.Contains(MakeSortedTriKey(highWork, tid)))
                    count++;
            }
            return count;
        }

        struct ClosestOrientationVisitor : DMeshAABBTree3.ITreeVisitor
        {
            public DMesh3 HighWork;
            public Vector3d[] HighFaceNormals;
            public Vector3d PLow;
            public Vector3d NLow;
            public double DTieSqr;
            public int BestTid;
            public double BestDistSqr;
            public double BestDot;

            public bool NextBox(ref AxisAlignedBox3d box, int depth)
            {
                return box.DistanceSquared(PLow) <= DTieSqr;
            }

            public void NextTriangle(int tid)
            {
                double dSqr = MeshQueries.TriDistanceSqr(HighWork, tid, PLow);
                if (dSqr > DTieSqr)
                    return;
                double dot = HighFaceNormals[tid].Dot(NLow);
                if (dot <= 0.0)
                    return;
                if (BestTid == DMesh3.InvalidID
                    || dSqr < BestDistSqr
                    || (dSqr == BestDistSqr && (dot > BestDot || (dot == BestDot && tid < BestTid)))) {
                    BestTid = tid;
                    BestDistSqr = dSqr;
                    BestDot = dot;
                }
            }
        }

        struct SameFacingExistsVisitor : DMeshAABBTree3.ITreeVisitor
        {
            public DMesh3 HighWork;
            public Vector3d[] HighFaceNormals;
            public Vector3d PLow;
            public Vector3d NLow;
            public double MaxDistSqr;
            public bool Found;

            public bool NextBox(ref AxisAlignedBox3d box, int depth)
            {
                return !Found && box.DistanceSquared(PLow) <= MaxDistSqr;
            }

            public void NextTriangle(int tid)
            {
                if (Found)
                    return;
                if (MeshQueries.TriDistanceSqr(HighWork, tid, PLow) > MaxDistSqr)
                    return;
                if (HighFaceNormals[tid].Dot(NLow) > 0.0)
                    Found = true;
            }
        }

        static int FindClosestSourceTriangle(
            DMesh3 highWork,
            DMeshAABBTree3 highTree,
            Vector3d[] highFaceNormals,
            Vector3d pLow,
            Vector3d nLow,
            double maxMatchDistLocal,
            double matchScale,
            out double hitDistLocal,
            out bool wrongSideWithSameFacingAlt)
        {
            wrongSideWithSameFacingAlt = false;
            int bestId = highTree.FindNearestTriangle(pLow, out double dMinSqr, maxMatchDistLocal);
            if (bestId == DMesh3.InvalidID) {
                hitDistLocal = double.MaxValue;
                return DMesh3.InvalidID;
            }
            double dMin = Math.Sqrt(Math.Max(0.0, dMinSqr));
            if (highFaceNormals[bestId].Dot(nLow) >= 0.25) {
                hitDistLocal = dMin;
                return bestId;
            }

            double dTie = Math.Min(Math.Max(dMin * 1.05, dMin + 1e-4 * matchScale), maxMatchDistLocal);
            double dTieSqr = dTie < 1e150 ? dTie * dTie : double.MaxValue;
            var visitor = new ClosestOrientationVisitor {
                HighWork = highWork,
                HighFaceNormals = highFaceNormals,
                PLow = pLow,
                NLow = nLow,
                DTieSqr = dTieSqr,
                BestTid = DMesh3.InvalidID,
                BestDistSqr = double.MaxValue,
                BestDot = double.NegativeInfinity
            };
            highTree.DoTraversal(ref visitor);
            if (visitor.BestTid != DMesh3.InvalidID) {
                hitDistLocal = Math.Sqrt(Math.Max(0.0, visitor.BestDistSqr));
                return visitor.BestTid;
            }

            // Never reject the closest match solely because source winding faces backwards,
            // but flag it uncertain if a same-facing triangle exists within min(maxMatchDistLocal, 0.05 * matchScale).
            if (highFaceNormals[bestId].Dot(nLow) < 0.0) {
                double altMaxDist = Math.Min(maxMatchDistLocal, 0.05 * matchScale);
                double maxDistSqr = altMaxDist < 1e150 ? altMaxDist * altMaxDist : double.MaxValue;
                var altVisitor = new SameFacingExistsVisitor {
                    HighWork = highWork,
                    HighFaceNormals = highFaceNormals,
                    PLow = pLow,
                    NLow = nLow,
                    MaxDistSqr = maxDistSqr,
                    Found = false
                };
                highTree.DoTraversal(ref altVisitor);
                wrongSideWithSameFacingAlt = altVisitor.Found;
            }
            hitDistLocal = dMin;
            return bestId;
        }

        const double LayerSearchScaleFactor = 0.015;
        const double LayerCoplanarScaleFactor = 1e-5;
        const double LayerColorTolerance = 2.0 / 255.0;

        struct LayerHit
        {
            public int Tid;
            public double S;
            public Vector3d Bary;
            public Vector4d BaseColor;
            public double Roughness;
            public double Metallic;
            public Vector3d Emissive;
            public PbrAlphaMode AlphaMode;
            public float AlphaCutoff;
        }

        struct NormalLineLayerVisitor : DMeshAABBTree3.ITreeVisitor
        {
            public DMesh3 HighWork;
            public Vector3d[] HighFaceNormals;
            public Vector3d PLow;
            public Vector3d NLow;
            public Vector3d RayOrigin;
            public Vector3d LineDir;
            public double MaxDist;
            public double MaxRayT;
            public double BoxPad;
            public List<LayerHit> SameHits;
            public List<double> BackHits;

            public static bool SlabAxis(double o, double d, double minB, double maxB, ref double t0, ref double t1)
            {
                if (Math.Abs(d) < 1e-15)
                    return o >= minB && o <= maxB;
                double inv = 1.0 / d;
                double ta = (minB - o) * inv;
                double tb = (maxB - o) * inv;
                if (ta > tb) (ta, tb) = (tb, ta);
                if (ta > t0) t0 = ta;
                if (tb < t1) t1 = tb;
                return t0 <= t1;
            }

            public bool NextBox(ref AxisAlignedBox3d box, int depth)
            {
                double t0 = 0.0;
                double t1 = MaxRayT;
                return SlabAxis(RayOrigin.x, NLow.x, box.Min.x - BoxPad, box.Max.x + BoxPad, ref t0, ref t1)
                    && SlabAxis(RayOrigin.y, NLow.y, box.Min.y - BoxPad, box.Max.y + BoxPad, ref t0, ref t1)
                    && SlabAxis(RayOrigin.z, NLow.z, box.Min.z - BoxPad, box.Max.z + BoxPad, ref t0, ref t1);
            }

            public void NextTriangle(int tid)
            {
                double dot = HighFaceNormals[tid].Dot(NLow);
                bool same = dot >= 0.25;
                bool back = dot <= -0.25;
                if (!same && !back)
                    return;
                Vector3d v0 = Vector3d.Zero, v1 = Vector3d.Zero, v2 = Vector3d.Zero;
                HighWork.GetTriVertices(tid, ref v0, ref v1, ref v2);
                if (ExactRayTriangle.RayHitPerturbedDirection(RayOrigin, LineDir, v0, v1, v2) == ExactRayTriangle.Miss)
                    return;
                Vector3d triN = (v1 - v0).Cross(v2 - v0);
                double denom = triN.Dot(NLow);
                if (Math.Abs(denom) <= 0.0 || !MathUtil.IsFinite(denom))
                    return;
                double s = triN.Dot(v0 - PLow) / denom;
                if (!MathUtil.IsFinite(s) || s < -MaxDist || s > MaxDist)
                    return;
                if (same)
                    SameHits.Add(new LayerHit { Tid = tid, S = s });
                else
                    BackHits.Add(s);
            }
        }

        struct NormalLineLowLayerVisitor : DMeshAABBTree3.ITreeVisitor
        {
            public DMesh3 LowWork;
            public Vector3d[] LowFaceNormals;
            public int ExcludeTid;
            public Vector3d PLow;
            public Vector3d NLow;
            public Vector3d RayOrigin;
            public Vector3d LineDir;
            public double MaxDist;
            public double MaxRayT;
            public double BoxPad;
            public double CoplanarEps;
            public List<double> LowHits;

            public bool NextBox(ref AxisAlignedBox3d box, int depth)
            {
                double t0 = 0.0;
                double t1 = MaxRayT;
                return NormalLineLayerVisitor.SlabAxis(RayOrigin.x, NLow.x, box.Min.x - BoxPad, box.Max.x + BoxPad, ref t0, ref t1)
                    && NormalLineLayerVisitor.SlabAxis(RayOrigin.y, NLow.y, box.Min.y - BoxPad, box.Max.y + BoxPad, ref t0, ref t1)
                    && NormalLineLayerVisitor.SlabAxis(RayOrigin.z, NLow.z, box.Min.z - BoxPad, box.Max.z + BoxPad, ref t0, ref t1);
            }

            public void NextTriangle(int lt)
            {
                if (lt == ExcludeTid)
                    return;
                if (LowFaceNormals[lt].Dot(NLow) < 0.25)
                    return;
                Vector3d v0 = Vector3d.Zero, v1 = Vector3d.Zero, v2 = Vector3d.Zero;
                LowWork.GetTriVertices(lt, ref v0, ref v1, ref v2);
                if (ExactRayTriangle.RayHitPerturbedDirection(RayOrigin, LineDir, v0, v1, v2) == ExactRayTriangle.Miss)
                    return;
                Vector3d triN = (v1 - v0).Cross(v2 - v0);
                double denom = triN.Dot(NLow);
                if (Math.Abs(denom) <= 0.0 || !MathUtil.IsFinite(denom))
                    return;
                double s = triN.Dot(v0 - PLow) / denom;
                if (!MathUtil.IsFinite(s) || Math.Abs(s) <= CoplanarEps || s < -MaxDist || s > MaxDist)
                    return;
                LowHits.Add(s);
            }
        }

#pragma warning disable G3EXP007
        static bool HasOnlyUniformSingleMaterial(IReadOnlyList<BakeMaterial> mats)
        {
            return mats.Count == 1
                && mats[0].BaseColorTexture == null
                && mats[0].MetallicRoughnessTexture == null
                && mats[0].EmissiveTexture == null;
        }

        static bool PbrValuesDiffer(in LayerHit a, in LayerHit b, bool wantBaseColor, bool wantMr, bool wantEmissive)
        {
            if (wantBaseColor) {
                if (Math.Abs(BakeTexture.LinearToSrgbUnit(a.BaseColor.x) - BakeTexture.LinearToSrgbUnit(b.BaseColor.x)) > LayerColorTolerance
                    || Math.Abs(BakeTexture.LinearToSrgbUnit(a.BaseColor.y) - BakeTexture.LinearToSrgbUnit(b.BaseColor.y)) > LayerColorTolerance
                    || Math.Abs(BakeTexture.LinearToSrgbUnit(a.BaseColor.z) - BakeTexture.LinearToSrgbUnit(b.BaseColor.z)) > LayerColorTolerance
                    || Math.Abs(a.BaseColor.w - b.BaseColor.w) > LayerColorTolerance)
                    return true;
            }
            if (wantMr) {
                if (Math.Abs(a.Roughness - b.Roughness) > LayerColorTolerance
                    || Math.Abs(a.Metallic - b.Metallic) > LayerColorTolerance)
                    return true;
            }
            if (wantEmissive) {
                if (Math.Abs(BakeTexture.LinearToSrgbUnit(a.Emissive.x) - BakeTexture.LinearToSrgbUnit(b.Emissive.x)) > LayerColorTolerance
                    || Math.Abs(BakeTexture.LinearToSrgbUnit(a.Emissive.y) - BakeTexture.LinearToSrgbUnit(b.Emissive.y)) > LayerColorTolerance
                    || Math.Abs(BakeTexture.LinearToSrgbUnit(a.Emissive.z) - BakeTexture.LinearToSrgbUnit(b.Emissive.z)) > LayerColorTolerance)
                    return true;
            }
            return false;
        }

        const int MaxLayerCandidatesPerLowTri = 64;

        struct LayerCandidate
        {
            public int Tid;
            public double UMin;
            public double UMax;
            public double VMin;
            public double VMax;
        }

        sealed class LayerCandidateIndex
        {
            public readonly int[] SameStart;
            public readonly int[] SameCount;
            public readonly int[] BackStart;
            public readonly int[] BackCount;
            public readonly Vector3d[] UAxis;
            public readonly Vector3d[] VAxis;
            public readonly LayerCandidate[] SameCandidates;
            public readonly LayerCandidate[] BackCandidates;

            public LayerCandidateIndex(
                int[] sameStart,
                int[] sameCount,
                int[] backStart,
                int[] backCount,
                Vector3d[] uAxis,
                Vector3d[] vAxis,
                LayerCandidate[] sameCandidates,
                LayerCandidate[] backCandidates)
            {
                SameStart = sameStart;
                SameCount = sameCount;
                BackStart = backStart;
                BackCount = backCount;
                UAxis = uAxis;
                VAxis = vAxis;
                SameCandidates = sameCandidates;
                BackCandidates = backCandidates;
            }
        }

        struct LayerCandidateQueryVisitor : DMeshAABBTree3.ITreeVisitor
        {
            public DMesh3 HighWork;
            public Vector3d[] HighFaceNormals;
            public AxisAlignedBox3d QueryBox;
            public Vector3d NLow;
            public Vector3d UAxis;
            public Vector3d VAxis;
            public double Pad2D;
            public int MaxTotal;
            public bool Overflow;
            public List<LayerCandidate> SameList;
            public List<LayerCandidate> BackList;

            public bool NextBox(ref AxisAlignedBox3d box, int depth)
            {
                return !Overflow && box.IntersectsOrTouches(QueryBox);
            }

            public void NextTriangle(int tid)
            {
                if (Overflow)
                    return;
                double dot = HighFaceNormals[tid].Dot(NLow);
                bool same = dot >= 0.25;
                bool back = dot <= -0.25;
                if (!same && !back)
                    return;
                Vector3d v0 = Vector3d.Zero, v1 = Vector3d.Zero, v2 = Vector3d.Zero;
                HighWork.GetTriVertices(tid, ref v0, ref v1, ref v2);
                double u0 = v0.Dot(UAxis), u1 = v1.Dot(UAxis), u2 = v2.Dot(UAxis);
                double w0 = v0.Dot(VAxis), w1 = v1.Dot(VAxis), w2 = v2.Dot(VAxis);
                double uMin = Math.Min(u0, Math.Min(u1, u2)) - Pad2D;
                double uMax = Math.Max(u0, Math.Max(u1, u2)) + Pad2D;
                double vMin = Math.Min(w0, Math.Min(w1, w2)) - Pad2D;
                double vMax = Math.Max(w0, Math.Max(w1, w2)) + Pad2D;
                if (SameList.Count + BackList.Count >= MaxTotal) {
                    Overflow = true;
                    return;
                }
                var cand = new LayerCandidate {
                    Tid = tid,
                    UMin = uMin,
                    UMax = uMax,
                    VMin = vMin,
                    VMax = vMax
                };
                if (same)
                    SameList.Add(cand);
                else
                    BackList.Add(cand);
            }
        }

        static LayerCandidateIndex BuildLayerCandidateIndex(
            DMesh3 highWork,
            DMeshAABBTree3 highTree,
            Vector3d[] highFaceNormals,
            Vector3d[] triPosA,
            Vector3d[] triPosB,
            Vector3d[] triPosC,
            Vector3d[] lowFaceNormals,
            int numLowTris,
            double layerDistLocal,
            double matchScale)
        {
            var sameStart = new int[numLowTris];
            var sameCount = new int[numLowTris];
            var backStart = new int[numLowTris];
            var backCount = new int[numLowTris];
            var uAxes = new Vector3d[numLowTris];
            var vAxes = new Vector3d[numLowTris];
            var allSame = new List<LayerCandidate>(numLowTris * 2);
            var allBack = new List<LayerCandidate>(numLowTris);
            var tmpSame = new List<LayerCandidate>(MaxLayerCandidatesPerLowTri);
            var tmpBack = new List<LayerCandidate>(MaxLayerCandidatesPerLowTri);

            double rayOffset = 1.01 * layerDistLocal;
            double boxPad3D = 1e-5 * matchScale;
            double pad2D = 1e-6 * matchScale;

            for (int tid = 0; tid < numLowTris; ++tid) {
                Vector3d n = lowFaceNormals[tid];
                if (n == Vector3d.Zero || !MathUtil.IsFinite(n.x) || !MathUtil.IsFinite(n.y) || !MathUtil.IsFinite(n.z)) {
                    sameStart[tid] = -1;
                    continue;
                }
                Vector3d refAxis = Math.Abs(n.x) < 0.9 ? Vector3d.AxisX : Vector3d.AxisY;
                Vector3d uAxis = n.Cross(refAxis).Normalized;
                Vector3d vAxis = n.Cross(uAxis);
                if (uAxis == Vector3d.Zero || vAxis == Vector3d.Zero) {
                    sameStart[tid] = -1;
                    continue;
                }
                uAxes[tid] = uAxis;
                vAxes[tid] = vAxis;

                Vector3d a = triPosA[tid], b = triPosB[tid], c = triPosC[tid];
                Vector3d off = rayOffset * n;
                AxisAlignedBox3d qbox = AxisAlignedBox3d.Empty;
                qbox.Contain(a - off); qbox.Contain(a + off);
                qbox.Contain(b - off); qbox.Contain(b + off);
                qbox.Contain(c - off); qbox.Contain(c + off);
                qbox.Min = new Vector3d(qbox.Min.x - boxPad3D, qbox.Min.y - boxPad3D, qbox.Min.z - boxPad3D);
                qbox.Max = new Vector3d(qbox.Max.x + boxPad3D, qbox.Max.y + boxPad3D, qbox.Max.z + boxPad3D);

                tmpSame.Clear();
                tmpBack.Clear();
                var visitor = new LayerCandidateQueryVisitor {
                    HighWork = highWork,
                    HighFaceNormals = highFaceNormals,
                    QueryBox = qbox,
                    NLow = n,
                    UAxis = uAxis,
                    VAxis = vAxis,
                    Pad2D = pad2D,
                    MaxTotal = MaxLayerCandidatesPerLowTri,
                    Overflow = false,
                    SameList = tmpSame,
                    BackList = tmpBack
                };
                highTree.DoTraversal(ref visitor);
                if (visitor.Overflow) {
                    sameStart[tid] = -1;
                    continue;
                }
                if (tmpSame.Count < 2) {
                    sameStart[tid] = 0;
                    sameCount[tid] = 0;
                    backStart[tid] = 0;
                    backCount[tid] = 0;
                    continue;
                }
                sameStart[tid] = allSame.Count;
                sameCount[tid] = tmpSame.Count;
                allSame.AddRange(tmpSame);
                backStart[tid] = allBack.Count;
                backCount[tid] = tmpBack.Count;
                if (tmpBack.Count > 0)
                    allBack.AddRange(tmpBack);
            }

            return new LayerCandidateIndex(
                sameStart, sameCount, backStart, backCount, uAxes, vAxes,
                allSame.ToArray(), allBack.ToArray());
        }

        static void TestLayerCandidate(
            DMesh3 highWork,
            int tid,
            bool isSame,
            Vector3d pLow,
            Vector3d matchNormal,
            Vector3d rayOrigin,
            Vector3d lineDir,
            double maxDist,
            List<LayerHit> sameHits,
            List<double> backHits)
        {
            Vector3d v0 = Vector3d.Zero, v1 = Vector3d.Zero, v2 = Vector3d.Zero;
            highWork.GetTriVertices(tid, ref v0, ref v1, ref v2);
            if (ExactRayTriangle.RayHitPerturbedDirection(rayOrigin, lineDir, v0, v1, v2) == ExactRayTriangle.Miss)
                return;
            Vector3d triN = (v1 - v0).Cross(v2 - v0);
            double denom = triN.Dot(matchNormal);
            if (Math.Abs(denom) <= 0.0 || !MathUtil.IsFinite(denom))
                return;
            double s = triN.Dot(v0 - pLow) / denom;
            if (!MathUtil.IsFinite(s) || s < -maxDist || s > maxDist)
                return;
            if (isSame)
                sameHits.Add(new LayerHit { Tid = tid, S = s });
            else
                backHits.Add(s);
        }

        static void ResolveOverlappingSourceLayers(
            DMesh3 highWork,
            DMeshAABBTree3 highTree,
            Vector3d[] highFaceNormals,
            DMesh3 lowWork,
            DMeshAABBTree3 lowTree,
            Vector3d[] lowFaceNormals,
            int lowTid,
            LayerCandidateIndex? candidateIndex,
            Vector2d[]? compactHighCornerUvs,
            int[]? compactHighTriMats,
            IReadOnlyList<BakeMaterial> sourceMats,
            bool wantBaseColor,
            bool wantMr,
            bool wantEmissive,
            Vector3d pLow,
            Vector3d matchNormal,
            double layerDistLocal,
            double matchScale,
            List<LayerHit> sameHits,
            List<double> backHits,
            List<double> lowHits,
            ref int pbrHitTid,
            ref double hitDistLocal,
            out bool hasCustomBary,
            out Vector3d customBary,
            out bool layerUncertain)
        {
            hasCustomBary = false;
            customBary = Vector3d.Zero;
            layerUncertain = false;

            if (layerDistLocal <= 0.0 || highFaceNormals[pbrHitTid].Dot(matchNormal) < 0.25)
                return;

            sameHits.Clear();
            backHits.Clear();
            double rayOffset = 1.01 * layerDistLocal;
            Vector3d rayOrigin = Vector3d.Zero;
            Vector3d lineDir = Vector3d.Zero;

            int candStart = candidateIndex != null ? candidateIndex.SameStart[lowTid] : -1;
            if (candidateIndex != null && candStart >= 0) {
                int sCount = candidateIndex.SameCount[lowTid];
                if (sCount < 2)
                    return;
                Vector3d uAxis = candidateIndex.UAxis[lowTid];
                Vector3d vAxis = candidateIndex.VAxis[lowTid];
                double pu = pLow.Dot(uAxis);
                double pv = pLow.Dot(vAxis);
                LayerCandidate[] sameCands = candidateIndex.SameCandidates;
                int sEnd = candStart + sCount;
                int boxPasses = 0;
                for (int ci = candStart; ci < sEnd; ++ci) {
                    LayerCandidate cand = sameCands[ci];
                    if (pu >= cand.UMin && pu <= cand.UMax && pv >= cand.VMin && pv <= cand.VMax) {
                        if (++boxPasses >= 2)
                            break;
                    }
                }
                if (boxPasses < 2)
                    return;

                rayOrigin = pLow - rayOffset * matchNormal;
                lineDir = ExactRayTriangle.LineDirection(rayOrigin, matchNormal);
                for (int ci = candStart; ci < sEnd; ++ci) {
                    LayerCandidate cand = sameCands[ci];
                    if (pu >= cand.UMin && pu <= cand.UMax && pv >= cand.VMin && pv <= cand.VMax) {
                        TestLayerCandidate(
                            highWork, cand.Tid, isSame: true,
                            pLow, matchNormal, rayOrigin, lineDir, layerDistLocal,
                            sameHits, backHits);
                    }
                }
                if (sameHits.Count < 2)
                    return;
                int bCount = candidateIndex.BackCount[lowTid];
                if (bCount > 0) {
                    int bStart = candidateIndex.BackStart[lowTid];
                    int bEnd = bStart + bCount;
                    LayerCandidate[] backCands = candidateIndex.BackCandidates;
                    for (int ci = bStart; ci < bEnd; ++ci) {
                        LayerCandidate cand = backCands[ci];
                        if (pu >= cand.UMin && pu <= cand.UMax && pv >= cand.VMin && pv <= cand.VMax) {
                            TestLayerCandidate(
                                highWork, cand.Tid, isSame: false,
                                pLow, matchNormal, rayOrigin, lineDir, layerDistLocal,
                                sameHits, backHits);
                        }
                    }
                }
            } else {
                rayOrigin = pLow - rayOffset * matchNormal;
                lineDir = ExactRayTriangle.LineDirection(rayOrigin, matchNormal);
                var visitor = new NormalLineLayerVisitor {
                    HighWork = highWork,
                    HighFaceNormals = highFaceNormals,
                    PLow = pLow,
                    NLow = matchNormal,
                    RayOrigin = rayOrigin,
                    LineDir = lineDir,
                    MaxDist = layerDistLocal,
                    MaxRayT = 2.02 * layerDistLocal,
                    BoxPad = 1e-7 * matchScale,
                    SameHits = sameHits,
                    BackHits = backHits
                };
                highTree.DoTraversal(ref visitor);
                if (sameHits.Count < 2)
                    return;
            }

            double sAnchor = 0.0;
            bool foundAnchor = false;
            for (int i = 0; i < sameHits.Count; ++i) {
                if (sameHits[i].Tid == pbrHitTid) {
                    sAnchor = sameHits[i].S;
                    foundAnchor = true;
                    break;
                }
            }
            if (!foundAnchor) {
                double bestAbs = double.MaxValue;
                int bestTid = int.MaxValue;
                for (int i = 0; i < sameHits.Count; ++i) {
                    double absS = Math.Abs(sameHits[i].S);
                    if (absS < bestAbs || (absS == bestAbs && sameHits[i].Tid < bestTid)) {
                        bestAbs = absS;
                        bestTid = sameHits[i].Tid;
                        sAnchor = sameHits[i].S;
                    }
                }
            }

            double coplanarEps = LayerCoplanarScaleFactor * matchScale;
            if (backHits.Count > 0) {
                int w = 0;
                for (int i = 0; i < sameHits.Count; ++i) {
                    LayerHit h = sameHits[i];
                    bool blocked = false;
                    if (h.S > sAnchor + coplanarEps) {
                        double loS = sAnchor + coplanarEps;
                        double hiS = h.S - coplanarEps;
                        for (int bi = 0; bi < backHits.Count; ++bi) {
                            double sBack = backHits[bi];
                            if (sBack > loS && sBack < hiS) {
                                blocked = true;
                                break;
                            }
                        }
                    }
                    if (!blocked)
                        sameHits[w++] = h;
                }
                if (w < sameHits.Count)
                    sameHits.RemoveRange(w, sameHits.Count - w);
                if (sameHits.Count < 2)
                    return;
            }

            // Ignore separated source layers that are already owned by a separate same-facing surface in lowWork.
            // Coplanar conflicts (|h.S - sAnchor| <= coplanarEps) are never filtered out.
            lowHits.Clear();
            var lowVisitor = new NormalLineLowLayerVisitor {
                LowWork = lowWork,
                LowFaceNormals = lowFaceNormals,
                ExcludeTid = lowTid,
                PLow = pLow,
                NLow = matchNormal,
                RayOrigin = rayOrigin,
                LineDir = lineDir,
                MaxDist = layerDistLocal,
                MaxRayT = 2.02 * layerDistLocal,
                BoxPad = 1e-7 * matchScale,
                CoplanarEps = coplanarEps,
                LowHits = lowHits
            };
            lowTree.DoTraversal(ref lowVisitor);
            if (lowHits.Count > 0) {
                int w = 0;
                for (int i = 0; i < sameHits.Count; ++i) {
                    LayerHit h = sameHits[i];
                    double gapFromAnchor = Math.Abs(h.S - sAnchor);
                    bool ownedByOtherLow = false;
                    if (gapFromAnchor > coplanarEps) {
                        double halfGap = 0.5 * gapFromAnchor;
                        for (int li = 0; li < lowHits.Count; ++li) {
                            if (Math.Abs(lowHits[li] - h.S) < halfGap) {
                                ownedByOtherLow = true;
                                break;
                            }
                        }
                    }
                    if (!ownedByOtherLow)
                        sameHits[w++] = h;
                }
                if (w < sameHits.Count)
                    sameHits.RemoveRange(w, sameHits.Count - w);
                if (sameHits.Count < 2)
                    return;
            }

            // Sort descending by S (outermost along +matchNormal first), tie-break ascending Tid.
            for (int i = 1; i < sameHits.Count; ++i) {
                LayerHit key = sameHits[i];
                int j = i - 1;
                while (j >= 0 && (sameHits[j].S < key.S || (sameHits[j].S == key.S && sameHits[j].Tid > key.Tid))) {
                    sameHits[j + 1] = sameHits[j];
                    j--;
                }
                sameHits[j + 1] = key;
            }

            bool anchorSkippedInvisible = false;
            int visCount = 0;
            for (int i = 0; i < sameHits.Count; ++i) {
                LayerHit h = sameHits[i];
                Index3i htv = highWork.GetTriangle(h.Tid);
                Vector3d pHit = pLow + h.S * matchNormal;
                Vector3d bary = MeshAttributeTransfer.LocalBarycentric(
                    pHit, highWork.GetVertex(htv.a), highWork.GetVertex(htv.b), highWork.GetVertex(htv.c), clamp: true);
                Vector2d suv;
                if (compactHighCornerUvs != null) {
                    int sb = 3 * h.Tid;
                    suv = bary.x * compactHighCornerUvs[sb]
                        + bary.y * compactHighCornerUvs[sb + 1]
                        + bary.z * compactHighCornerUvs[sb + 2];
                } else if (highWork.HasVertexUVs) {
                    suv = bary.x * (Vector2d)highWork.GetVertexUV(htv.a)
                        + bary.y * (Vector2d)highWork.GetVertexUV(htv.b)
                        + bary.z * (Vector2d)highWork.GetVertexUV(htv.c);
                } else {
                    suv = Vector2d.Zero;
                }
                int matIdx = compactHighTriMats != null ? compactHighTriMats[h.Tid] : 0;
                BakeMaterial mat = sourceMats[matIdx];
                EvaluateSourceMaterial(
                    mat, suv, wantBaseColor, wantMr, wantEmissive,
                    out Vector4d bc, out double rough, out double metal, out Vector3d em);
                if (wantBaseColor) {
                    if ((mat.AlphaMode == PbrAlphaMode.Mask && bc.w < mat.AlphaCutoff)
                        || (mat.AlphaMode == PbrAlphaMode.Blend && bc.w <= 0.01)) {
                        if (h.Tid == pbrHitTid)
                            anchorSkippedInvisible = true;
                        continue;
                    }
                }
                h.Bary = bary;
                h.BaseColor = bc;
                h.Roughness = rough;
                h.Metallic = metal;
                h.Emissive = em;
                h.AlphaMode = mat.AlphaMode;
                h.AlphaCutoff = mat.AlphaCutoff;
                sameHits[visCount++] = h;
            }
            if (anchorSkippedInvisible && visCount >= 1)
                layerUncertain = true;
            if (visCount < 2)
                return;

            LayerHit outer = sameHits[0];
            int diffIdx = -1;
            for (int i = 1; i < visCount; ++i) {
                if (PbrValuesDiffer(in outer, sameHits[i], wantBaseColor, wantMr, wantEmissive)) {
                    diffIdx = i;
                    break;
                }
            }
            if (diffIdx < 0)
                return;

            LayerHit other = sameHits[diffIdx];
            bool semiTransparentOuter = wantBaseColor && outer.AlphaMode == PbrAlphaMode.Blend && outer.BaseColor.w < 0.99;
            bool coplanarConflict = (outer.S - other.S) <= coplanarEps;
            if (semiTransparentOuter || coplanarConflict) {
                layerUncertain = true;
                if (!coplanarConflict && outer.S > sAnchor + coplanarEps) {
                    pbrHitTid = outer.Tid;
                    hasCustomBary = true;
                    customBary = outer.Bary;
                    hitDistLocal = Math.Abs(outer.S);
                }
                return;
            }

            if (outer.Tid != pbrHitTid) {
                bool diffFromClosest = true;
                for (int i = 0; i < visCount; ++i) {
                    if (sameHits[i].Tid == pbrHitTid) {
                        diffFromClosest = PbrValuesDiffer(in outer, sameHits[i], wantBaseColor, wantMr, wantEmissive);
                        break;
                    }
                }
                if (diffFromClosest)
                    layerUncertain = true;
            }

            pbrHitTid = outer.Tid;
            hasCustomBary = true;
            customBary = outer.Bary;
            hitDistLocal = Math.Abs(outer.S);
        }
#pragma warning restore G3EXP007
    }
}
