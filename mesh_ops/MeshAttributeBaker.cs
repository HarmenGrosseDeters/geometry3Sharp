// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
#nullable enable
using System;
using System.Collections.Generic;
using System.Globalization;
using System.Threading;
using g3.CoreMathPort;

namespace g3
{
    /// <summary>Result status of <see cref="MeshAttributeBaker"/>.</summary>
    public enum MeshAttributeBakerStatus
    {
        /// <summary>All requested attribute maps were baked successfully.</summary>
        Success = 0,
        /// <summary>Input meshes, dimensions, caps, or baking options were invalid.</summary>
        InvalidInput = 1,
        /// <summary>Baking was stopped via <see cref="MeshAttributeBaker.Cancel"/>.</summary>
        Cancelled = 2,
        /// <summary>Baking completed and output buffers are populated, but at least 5% of the rasterized texels had no first-search source match (PBR channels: unmatched plus filled by the second search) or no ray hit (geometric channels); see <see cref="MeshAttributeBaker.Error"/>, <see cref="MeshAttributeBaker.UnmatchedMask"/>, and <see cref="MeshAttributeBaker.FilledMask"/>. These masks describe the colours if PBR and geometric channels are baked together; misses of the geometric channels are then reported in <see cref="MeshAttributeBaker.Error"/> only, and gutter dilation fills them from their neighbours.</summary>
        PartialSuccess = 3
    }

    /// <summary>Tangent-space normal map Y-axis convention.</summary>
    public enum NormalMapConvention
    {
        /// <summary>OpenGL / Godot / glTF / Blender convention (+Y green channel aligned with image-up).</summary>
        OpenGL = 0,
        /// <summary>DirectX / Unreal convention (+Y green channel aligned with image-down).</summary>
        DirectX = 1
    }

    /// <summary>Attribute channels produced by <see cref="MeshAttributeBaker"/>.</summary>
    [Flags]
    public enum BakeChannels
    {
        /// <summary>No channels.</summary>
        None = 0,
        /// <summary>Unit tangent-space normals (<c>float[W * H * 3]</c>, range <c>[-1, 1]</c>).</summary>
        TangentSpaceNormal = 1 << 0,
        /// <summary>Unit object-space normals (<c>float[W * H * 3]</c>, range <c>[-1, 1]</c>).</summary>
        ObjectSpaceNormal = 1 << 1,
        /// <summary>Cosine-weighted ambient occlusion (<c>float[W * H]</c>, <c>0</c> occluded to <c>1</c> open).</summary>
        AmbientOcclusion = 1 << 2,
        /// <summary>Signed displacement height along low-poly normal (<c>float[W * H]</c>).</summary>
        SignedHeight = 1 << 3,
        /// <summary>Scale-normalized signed mean curvature estimate (<c>float[W * H]</c>, convex &gt; 0, concave &lt; 0).</summary>
        Curvature = 1 << 4,
        /// <summary>Experimental (#4634): linear RGBA base color (<c>float[W * H * 4]</c>).</summary>
        BaseColor = 1 << 5,
        /// <summary>Experimental (#4634): linear metallic-roughness (<c>float[W * H * 2]</c>, layout <c>(roughness, metallic)</c>).</summary>
        MetallicRoughness = 1 << 6,
        /// <summary>Experimental (#4634): linear RGB emissive (<c>float[W * H * 3]</c>).</summary>
        Emissive = 1 << 7,
        /// <summary>All legacy geometric baking channels (unchanged default mask).</summary>
        All = TangentSpaceNormal | ObjectSpaceNormal | AmbientOcclusion | SignedHeight | Curvature
    }

    /// <summary>
    /// Deterministic high-poly to UV-mapped low-poly texture-space attribute baker reusing
    /// <see cref="DMeshAABBTree3"/>, <see cref="MeshAttributeTransfer.LocalBarycentric"/>, and <see cref="MeshTangents"/>.
    /// Supports tangent-space normals (OpenGL/Godot +Y or DirectX -Y), object-space normals, cosine-weighted
    /// Fibonacci hemisphere ambient occlusion, signed height, signed mean curvature, inline 2x2 supersampling,
    /// deterministic multi-pass BFS gutter dilation, and experimental PBR texture transfer
    /// (<see cref="BakeChannels.BaseColor"/>, <see cref="BakeChannels.MetallicRoughness"/>, <see cref="BakeChannels.Emissive"/>).
    /// </summary>
    /// <remarks>
    /// Uses <see cref="DMesh3Buffers"/> for compact geometry extraction and normalized working-mesh construction.
    /// Internally shifts and scales both meshes by an exact power of two derived from the low-poly mesh's
    /// used-triangle bounding box (using half-scaled spans near <c>double.MaxValue</c>), so ray/distance queries avoid
    /// overflow/underflow at <c>2^-540</c>, <c>2^540</c>, and far-from-origin offsets. Normal, AO, curvature, and coverage
    /// outputs are bit-identical across uniform power-of-two scales, and parallel tile execution is bit-identical to serial.
    /// By default UVs are clipped strictly to <c>[0, 1]^2</c> (set <see cref="WrapUVs"/> to <c>true</c> for tiled UV layouts
    /// such as <c>V in [1, 2]</c>); out-of-range triangles are counted in <see cref="OutOfUnitUvTriangleCount"/>.
    /// Overlapping UV triangles break ties deterministically by lowest triangle ID and are reported via
    /// <see cref="OverlappingUvTexelCount"/> and <see cref="OverlappingUvSampleCount"/>. If no texels fall inside
    /// <c>[0, 1]^2</c>, <see cref="Compute"/> returns <see cref="MeshAttributeBakerStatus.Success"/> with neutral buffers and
    /// <see cref="CoveredTexelCount"/> set to <c>0</c>.
    /// When at least 5% of rasterized texels (including no source hit at all) had no first-search source match in the PBR texture
    /// channels (<see cref="UnmatchedTexelCount"/> plus <see cref="FilledTexelCount"/>) or no ray hit in the geometric channels,
    /// <see cref="Compute"/> returns <see cref="MeshAttributeBakerStatus.PartialSuccess"/> while keeping the baked buffers.
    /// <see cref="Curvature"/> is multiplied by <c>sqrt(lowPolySurfaceArea / pi)</c> (invariant under translation, rotation,
    /// and uniform scale; bit-identical across <c>2^k</c>).
    /// <see cref="SignedHeight"/> and <see cref="Curvature"/> float32 outputs are clamped to <c>[-float.MaxValue, float.MaxValue]</c>
    /// so extreme double scales (e.g. <c>2^540</c>) and near-zero slivers never produce <c>±Infinity</c> or <c>NaN</c>.
    /// </remarks>
    public sealed partial class MeshAttributeBaker
    {
        /// <summary>Maximum allowed texture width or height (and <c>Width * Height &lt;= MaxResolution^2</c>).</summary>
        public const int MaxResolution = 8192;
        /// <summary>Maximum allowed ambient occlusion hemisphere rays per texel sample.</summary>
        public const int MaxAoSampleCount = 1024;
        /// <summary>Maximum allowed gutter dilation passes in pixels.</summary>
        public const int MaxDilationPixels = 256;

        // Minimum integer percentage of rasterized texels without a source at which Compute reports PartialSuccess (PBR: unmatched plus second-search-filled; geometric channels: no ray hit).
        internal const long PartialSuccessUnmatchedPercent = 5;
        const int TileHeight = 16;
        // Safety cap on per-axis UV tile repetitions when WrapUVs is enabled to avoid runaway rasterization on extreme UVs.
        const int MaxWrapTilesPerAxis = 4;
        // Golden ratio fractional increment for low-discrepancy azimuths (zero RNG).
        const double GoldenRatioFrac = 0.6180339887498949;
        // Exact 2 * pi multiplier matching MathUtil.TwoPI.
        const double TwoPi = MathUtil.TwoPI;
        // Minimum AO ray distance relative to normalized low-poly diagonal so ray bias stays well above double ULP.
        const double MinAoDistanceRelDiag = 1e-9;

        /// <summary>High-poly source mesh (never modified).</summary>
        public DMesh3? HighPoly { get; set; }
        /// <summary>UV-mapped low-poly target mesh (never modified).</summary>
        public DMesh3? LowPoly { get; set; }
        /// <summary>Output texture width in texels (<c>1..MaxResolution</c>, or <c>0</c> for automatic sizing when baking PBR texture channels; default <c>512</c>).</summary>
        public int Width { get; set; } = 512;
        /// <summary>Output texture height in texels (<c>1..MaxResolution</c>, or <c>0</c> for automatic sizing when baking PBR texture channels; default <c>512</c>).</summary>
        public int Height { get; set; } = 512;
        /// <summary>Inline per-texel supersampling factor (<c>1</c> or <c>2</c>, default <c>1</c>).</summary>
        public int SuperSampling { get; set; } = 1;
        /// <summary>
        /// Outward cage offset along the interpolated low-poly normal before shooting inward rays.
        /// When <c>0</c> (default), legacy geometric channels cast rays in <c>+N</c>/<c>-N</c> and PBR texture channels use closest-point matching with bounded orientation tie-breaking.
        /// </summary>
        public double CageOffset { get; set; } = 0.0;
        /// <summary>
        /// Maximum ray or first-search closest-point match distance in input units (<c>0</c> selects an automatic scale-relative or bulk-separation distance
        /// and, for PBR closest-point matching without a cage, enables the <c>0.2 * matchScale</c> second search recorded in <see cref="FilledMask"/>).
        /// Setting a positive value uses that limit and disables the second search.
        /// </summary>
        public double MaxRayDistance { get; set; } = 0.0;
        /// <summary>Number of deterministic BFS gutter dilation rings around covered texels (<c>0..MaxDilationPixels</c>, or <c>-1</c> for <c>max(4, EffectiveWidth / 128)</c> when baking PBR texture channels; default <c>8</c>).</summary>
        public int DilationPixels { get; set; } = 8;
        /// <summary>Green-channel convention for tangent-space normal maps (default <see cref="NormalMapConvention.OpenGL"/>).</summary>
        public NormalMapConvention NormalConvention { get; set; } = NormalMapConvention.OpenGL;
        /// <summary>
        /// UV vertical axis convention passed to <see cref="MeshTangents.UvOrigin"/> when constructing the low-poly
        /// tangent frame (default <see cref="UvOrigin.BottomLeft"/>). Set to <see cref="UvOrigin.TopLeft"/> for
        /// glTF 2.0 / Godot top-down UVs so tangent-space normal maps match glTF 2.0 (<c>B = sign * cross(N, T)</c> pointing toward image-up <c>-V</c>).
        /// </summary>
        public UvOrigin UvOrigin { get; set; } = UvOrigin.BottomLeft;
        /// <summary>Number of deterministic cosine-weighted Fibonacci hemisphere rays for AO (<c>1..MaxAoSampleCount</c>, default <c>32</c>).</summary>
        public int AoSampleCount { get; set; } = 32;
        /// <summary>Maximum occlusion ray distance for AO (<c>0</c> selects <c>0.5 * lowPolyDiag</c>).</summary>
        public double AoMaxDistance { get; set; } = 0.0;
        /// <summary>Linear scale multiplier applied to <see cref="SignedHeight"/> output values (default <c>1.0</c>).</summary>
        public double HeightScale { get; set; } = 1.0;
        /// <summary>Half-range used by <see cref="EncodeHeightRgba8"/> (<c>0</c> uses the automatic symmetric ray range).</summary>
        public double HeightRange { get; set; } = 0.0;
        /// <summary>When true, row <c>0</c> maps to UV <c>v = 1</c> (top-down image layout for <see cref="UvOrigin.BottomLeft"/>); default false maps row <c>0</c> to <c>v = 0</c>.</summary>
        public bool FlipV { get; set; } = false;
        /// <summary>
        /// When true, wraps UVs outside <c>[0, 1]^2</c> modulo <c>1</c> (tiled UV layouts such as <c>V in [1, 2]</c>);
        /// default false clips strictly to <c>[0, 1]^2</c>.
        /// </summary>
        public bool WrapUVs { get; set; } = false;
        /// <summary>Optional double-precision per-corner UVs for <see cref="LowPoly"/> (length &gt;= <c>3 * LowPoly.MaxTriangleID</c>), enabling UV seams without splitting mesh vertices.</summary>
        public Vector2d[]? LowPolyCornerUVs { get; set; }
        /// <summary>Optional double-precision per-corner normals for <see cref="LowPoly"/> (length &gt;= <c>3 * LowPoly.MaxTriangleID</c>).</summary>
        public Vector3d[]? LowPolyCornerNormals { get; set; }
        /// <summary>Bitmask of channels to bake (default <see cref="BakeChannels.TangentSpaceNormal"/>).</summary>
        public BakeChannels Channels { get; set; } = BakeChannels.TangentSpaceNormal;
        /// <summary>When true (default), row tiles execute in parallel with bit-identical output to serial execution.</summary>
        public bool Parallel { get; set; } = true;
        /// <summary>Optional cooperative cancellation source checked periodically inside loops.</summary>
        public ProgressCancel? Cancel { get; set; }

        /// <summary>Status of the most recent <see cref="Compute"/> call.</summary>
        public MeshAttributeBakerStatus Status { get; private set; } = MeshAttributeBakerStatus.InvalidInput;
        /// <summary>Error or partial-success description when <see cref="Status"/> is not <see cref="MeshAttributeBakerStatus.Success"/>.</summary>
        public string Error { get; private set; } = string.Empty;

        /// <summary>Coverage mask (length <c>W * H</c>): true for texels hit by both low-poly UV rasterization and a high-poly ray.</summary>
        public bool[] CoverageMask { get; private set; } = Array.Empty<bool>();
        /// <summary>Baked tangent-space normal buffer (<c>float[W * H * 3]</c>) when requested.</summary>
        public float[] TangentSpaceNormals { get; private set; } = Array.Empty<float>();
        /// <summary>Baked object-space normal buffer (<c>float[W * H * 3]</c>) when requested.</summary>
        public float[] ObjectSpaceNormals { get; private set; } = Array.Empty<float>();
        /// <summary>Baked ambient occlusion buffer (<c>float[W * H]</c>) when requested.</summary>
        public float[] AmbientOcclusion { get; private set; } = Array.Empty<float>();
        /// <summary>Baked signed height buffer (<c>float[W * H]</c>, clamped to finite float32 range) when requested.</summary>
        public float[] SignedHeight { get; private set; } = Array.Empty<float>();
        /// <summary>Baked scale-normalized signed mean curvature buffer (<c>float[W * H]</c>, clamped to finite float32 range) when requested.</summary>
        public float[] Curvature { get; private set; } = Array.Empty<float>();

        /// <summary>Number of originally covered texels (excluding dilated gutter texels).</summary>
        public int CoveredTexelCount { get; private set; }
        /// <summary>Total number of rasterized sub-samples that hit the high-poly mesh.</summary>
        public int HitCount { get; private set; }
        /// <summary>Total number of rasterized sub-samples that missed the high-poly mesh.</summary>
        public int MissCount { get; private set; }
        /// <summary>Number of unfilled gutter texels filled by dilation.</summary>
        public int DilatedTexelCount { get; private set; }
        /// <summary>Number of texels where two or more low-poly UV triangles overlapped at least one sub-sample (deterministic lowest-triangle-ID winner).</summary>
        public int OverlappingUvTexelCount { get; private set; }
        /// <summary>Total number of redundant overlapping sub-sample writes ignored because a lower-ID low-poly triangle already claimed the sample.</summary>
        public int OverlappingUvSampleCount { get; private set; }
        /// <summary>Number of low-poly triangles with at least one corner UV outside <c>[0, 1]^2</c> prior to optional <see cref="WrapUVs"/>.</summary>
        public int OutOfUnitUvTriangleCount { get; private set; }

        double lastAutoHeightRange = 1.0;

        /// <summary>Creates a baker transferring attributes from <paramref name="highPoly"/> onto UV-mapped <paramref name="lowPoly"/>.</summary>
        public MeshAttributeBaker(DMesh3 highPoly, DMesh3 lowPoly)
        {
            HighPoly = highPoly;
            LowPoly = lowPoly;
        }

        /// <summary>Creates an uninitialized baker; assign <see cref="HighPoly"/> and <see cref="LowPoly"/> before calling <see cref="Compute"/>.</summary>
        public MeshAttributeBaker()
        {
        }

        /// <summary>Executes the attribute bake.</summary>
        /// <returns><c>true</c> if <see cref="Status"/> is <see cref="MeshAttributeBakerStatus.Success"/> or <see cref="MeshAttributeBakerStatus.PartialSuccess"/>.</returns>
        public bool Compute()
        {
            ResetState();

            DMesh3? highInput = HighPoly;
            DMesh3? lowInput = LowPoly;
            if (highInput == null || lowInput == null)
                return Fail(MeshAttributeBakerStatus.InvalidInput, "HighPoly and LowPoly meshes must be non-null.");
            if (highInput.TriangleCount <= 0)
                return Fail(MeshAttributeBakerStatus.InvalidInput, "HighPoly mesh has no triangles.");
            if (lowInput.TriangleCount <= 0)
                return Fail(MeshAttributeBakerStatus.InvalidInput, "LowPoly mesh has no triangles.");

            Vector2d[]? lowCornerUvsIn = LowPolyCornerUVs;
            Vector3d[]? lowCornerNormalsIn = LowPolyCornerNormals;
            if (!lowInput.HasVertexUVs && lowCornerUvsIn == null)
                return Fail(MeshAttributeBakerStatus.InvalidInput, "LowPoly mesh must have vertex UVs or LowPolyCornerUVs must be provided.");
            long reqLowCornerLen = 3L * lowInput.MaxTriangleID;
            if (lowCornerUvsIn != null && lowCornerUvsIn.Length < reqLowCornerLen)
                return Fail(MeshAttributeBakerStatus.InvalidInput, "LowPolyCornerUVs length must be at least 3 * LowPoly.MaxTriangleID.");
            if (lowCornerNormalsIn != null && lowCornerNormalsIn.Length < reqLowCornerLen)
                return Fail(MeshAttributeBakerStatus.InvalidInput, "LowPolyCornerNormals length must be at least 3 * LowPoly.MaxTriangleID.");

            bool wantTsNorm = (Channels & BakeChannels.TangentSpaceNormal) != 0;
            bool wantOsNorm = (Channels & BakeChannels.ObjectSpaceNormal) != 0;
            bool wantAo = (Channels & BakeChannels.AmbientOcclusion) != 0;
            bool wantHeight = (Channels & BakeChannels.SignedHeight) != 0;
            bool wantCurvature = (Channels & BakeChannels.Curvature) != 0;
            bool wantBaseColor = (Channels & BakeChannels.BaseColor) != 0;
            bool wantMr = (Channels & BakeChannels.MetallicRoughness) != 0;
            bool wantEmissive = (Channels & BakeChannels.Emissive) != 0;
            bool wantPbr = wantBaseColor || wantMr || wantEmissive;
            if (!wantTsNorm && !wantOsNorm && !wantAo && !wantHeight && !wantCurvature && !wantPbr)
                return Fail(MeshAttributeBakerStatus.InvalidInput, "At least one bake channel must be selected.");

            int minDim = wantPbr ? 0 : 1;
            if (Width < minDim || Width > MaxResolution || Height < minDim || Height > MaxResolution)
                return Fail(MeshAttributeBakerStatus.InvalidInput, wantPbr
                    ? "Width and Height must be in range 0..MaxResolution (0 selects automatic resolution)."
                    : "Width and Height must be in range 1..MaxResolution.");
            if (Width > 0 && Height > 0 && (long)Width * (long)Height > (long)MaxResolution * (long)MaxResolution)
                return Fail(MeshAttributeBakerStatus.InvalidInput, "Total pixel count exceeds MaxResolution * MaxResolution.");

            if (SuperSampling != 1 && SuperSampling != 2)
                return Fail(MeshAttributeBakerStatus.InvalidInput, "SuperSampling must be 1 or 2.");
            int minDil = wantPbr ? -1 : 0;
            if (DilationPixels < minDil || DilationPixels > MaxDilationPixels)
                return Fail(MeshAttributeBakerStatus.InvalidInput, wantPbr
                    ? "DilationPixels must be in range -1..MaxDilationPixels (-1 selects automatic gutter dilation)."
                    : "DilationPixels must be in range 0..MaxDilationPixels.");
            if (!MathUtil.IsFinite(CageOffset) || CageOffset < 0.0)
                return Fail(MeshAttributeBakerStatus.InvalidInput, "CageOffset must be finite and non-negative.");
            if (!MathUtil.IsFinite(MaxRayDistance) || MaxRayDistance < 0.0)
                return Fail(MeshAttributeBakerStatus.InvalidInput, "MaxRayDistance must be finite and non-negative.");
            if (!MathUtil.IsFinite(AoMaxDistance) || AoMaxDistance < 0.0)
                return Fail(MeshAttributeBakerStatus.InvalidInput, "AoMaxDistance must be finite and non-negative.");
            if (!MathUtil.IsFinite(HeightScale) || HeightScale <= 0.0)
                return Fail(MeshAttributeBakerStatus.InvalidInput, "HeightScale must be finite and positive.");
            if (!MathUtil.IsFinite(HeightRange) || HeightRange < 0.0)
                return Fail(MeshAttributeBakerStatus.InvalidInput, "HeightRange must be finite and non-negative.");
            if (NormalConvention != NormalMapConvention.OpenGL && NormalConvention != NormalMapConvention.DirectX)
                return Fail(MeshAttributeBakerStatus.InvalidInput, "Unsupported NormalMapConvention value.");
            if (UvOrigin != UvOrigin.BottomLeft && UvOrigin != UvOrigin.TopLeft)
                return Fail(MeshAttributeBakerStatus.InvalidInput, "Unsupported UvOrigin value.");

            if (wantAo && (AoSampleCount < 1 || AoSampleCount > MaxAoSampleCount))
                return Fail(MeshAttributeBakerStatus.InvalidInput, "AoSampleCount must be in range 1..MaxAoSampleCount.");

            Vector2d[]? highCornerUvsIn = HighPolyCornerUVs;
            int[]? highTriMatIdsIn = HighPolyTriangleMaterialIds;
#pragma warning disable G3EXP007
            IReadOnlyList<BakeMaterial>? sourceMats = SourceMaterials;
#pragma warning restore G3EXP007
            if (wantPbr) {
                string? matErr = ValidateSourceMaterials(sourceMats);
                if (matErr != null)
                    return Fail(MeshAttributeBakerStatus.InvalidInput, matErr);
                long reqHighTri = highInput.MaxTriangleID;
                if (highCornerUvsIn != null && highCornerUvsIn.Length < 3L * reqHighTri)
                    return Fail(MeshAttributeBakerStatus.InvalidInput, "HighPolyCornerUVs length must be at least 3 * HighPoly.MaxTriangleID.");
                if (highTriMatIdsIn != null && highTriMatIdsIn.Length < reqHighTri)
                    return Fail(MeshAttributeBakerStatus.InvalidInput, "HighPolyTriangleMaterialIds length must be at least HighPoly.MaxTriangleID.");
            }

            ProgressCancel? cancel = Cancel;
            object cancelGate = new object();
            int cancelled = 0;
            if (CheckCancelled(cancel, cancelGate, ref cancelled))
                return Fail(MeshAttributeBakerStatus.Cancelled, "Operation cancelled.");

            // Extract compact low-poly geometry via DMesh3Buffers (ascending triangle/vertex ID order, omitting unused vertices).
            CompactMeshBuffersDouble lowCompact = DMesh3Buffers.ToCompactBuffersDouble(lowInput, new MeshBufferExportOptions {
                IncludeNormals = true,
                IncludeUVs = true,
                IncludeColors = false,
                IncludeFaceGroups = false,
                IncludeIdMaps = true,
                OmitUnusedVertices = true
            });
            if (CheckCancelled(cancel, cancelGate, ref cancelled))
                return Fail(MeshAttributeBakerStatus.Cancelled, "Operation cancelled.");
            if (lowCompact.TriangleCount <= 0 || lowCompact.VertexCount <= 0)
                return Fail(MeshAttributeBakerStatus.InvalidInput, "LowPoly mesh has no valid triangles.");

            // Validate low-poly vertex attributes and compute used-triangle bounds for exact power-of-two normalization.
            Vector3d bMin = new Vector3d(double.PositiveInfinity, double.PositiveInfinity, double.PositiveInfinity);
            Vector3d bMax = new Vector3d(double.NegativeInfinity, double.NegativeInfinity, double.NegativeInfinity);
            double[] lowPos = lowCompact.Positions;
            float[]? lowUvs = lowCompact.UVs;
            float[]? lowNorms = lowCompact.Normals;
            for (int cv = 0; cv < lowCompact.VertexCount; ++cv) {
                if ((cv & 255) == 0 && CheckCancelled(cancel, cancelGate, ref cancelled))
                    return Fail(MeshAttributeBakerStatus.Cancelled, "Operation cancelled.");
                int p3 = 3 * cv;
                Vector3d p = new Vector3d(lowPos[p3], lowPos[p3 + 1], lowPos[p3 + 2]);
                if (!MeshTangents.IsFinite(p))
                    return Fail(MeshAttributeBakerStatus.InvalidInput, "LowPoly mesh contains non-finite vertex positions.");
                if (lowCornerUvsIn == null) {
                    if (lowUvs == null)
                        return Fail(MeshAttributeBakerStatus.InvalidInput, "LowPoly mesh must have vertex UVs.");
                    int p2 = 2 * cv;
                    if (!MathUtil.IsFinite(lowUvs[p2]) || !MathUtil.IsFinite(lowUvs[p2 + 1]))
                        return Fail(MeshAttributeBakerStatus.InvalidInput, "LowPoly mesh contains non-finite UV coordinates.");
                }
                if (lowCornerNormalsIn == null && lowNorms != null) {
                    if (!MathUtil.IsFinite(lowNorms[p3]) || !MathUtil.IsFinite(lowNorms[p3 + 1]) || !MathUtil.IsFinite(lowNorms[p3 + 2]))
                        return Fail(MeshAttributeBakerStatus.InvalidInput, "LowPoly mesh contains non-finite vertex normals.");
                }
                if (p.x < bMin.x) bMin.x = p.x; if (p.x > bMax.x) bMax.x = p.x;
                if (p.y < bMin.y) bMin.y = p.y; if (p.y > bMax.y) bMax.y = p.y;
                if (p.z < bMin.z) bMin.z = p.z; if (p.z > bMax.z) bMax.z = p.z;
            }

            // Remap optional per-corner UVs/normals from original LowPoly triangle IDs into compact triangle slots.
            int numLowTris = lowCompact.TriangleCount;
            int[] lowCompactToOrigTri = lowCompact.CompactToMeshTriangleId!;
            Vector2d[]? compactLowCornerUvs = null;
            Vector3d[]? compactLowCornerNormals = null;
            if (lowCornerUvsIn != null) {
                compactLowCornerUvs = new Vector2d[3 * numLowTris];
                for (int ct = 0; ct < numLowTris; ++ct) {
                    if ((ct & 255) == 0 && CheckCancelled(cancel, cancelGate, ref cancelled))
                        return Fail(MeshAttributeBakerStatus.Cancelled, "Operation cancelled.");
                    int origBase = 3 * lowCompactToOrigTri[ct];
                    int dstBase = 3 * ct;
                    for (int k = 0; k < 3; ++k) {
                        Vector2d uv = lowCornerUvsIn[origBase + k];
                        if (!MeshTangents.IsFinite(uv))
                            return Fail(MeshAttributeBakerStatus.InvalidInput, "LowPolyCornerUVs contains non-finite coordinates.");
                        compactLowCornerUvs[dstBase + k] = uv;
                    }
                }
            }
            if (lowCornerNormalsIn != null) {
                compactLowCornerNormals = new Vector3d[3 * numLowTris];
                for (int ct = 0; ct < numLowTris; ++ct) {
                    if ((ct & 255) == 0 && CheckCancelled(cancel, cancelGate, ref cancelled))
                        return Fail(MeshAttributeBakerStatus.Cancelled, "Operation cancelled.");
                    int origBase = 3 * lowCompactToOrigTri[ct];
                    int dstBase = 3 * ct;
                    for (int k = 0; k < 3; ++k) {
                        Vector3d cn = lowCornerNormalsIn[origBase + k];
                        if (!MeshTangents.IsFinite(cn))
                            return Fail(MeshAttributeBakerStatus.InvalidInput, "LowPolyCornerNormals contains non-finite coordinates.");
                        compactLowCornerNormals[dstBase + k] = cn;
                    }
                }
            }

            // Use half-scaled span when bounds are near double.MaxValue so [-1e308, +1e308] never overflows.
            bool hugeBounds = MeshTangents.MaxAbs(bMin) > 0.25 * double.MaxValue || MeshTangents.MaxAbs(bMax) > 0.25 * double.MaxValue;
            Vector3d span = hugeBounds
                ? new Vector3d(0.5 * bMax.x - 0.5 * bMin.x, 0.5 * bMax.y - 0.5 * bMin.y, 0.5 * bMax.z - 0.5 * bMin.z)
                : (bMax - bMin);
            double maxExtent = Math.Max(span.x, Math.Max(span.y, span.z));
            if (!(maxExtent > 0.0) || !MathUtil.IsFinite(maxExtent))
                return Fail(MeshAttributeBakerStatus.InvalidInput, "LowPoly mesh has zero or non-finite bounding extent.");

            // Shift to center only when far from origin (keeps exact 2^k bit identity near origin and avoids cancellation at 1e8).
            Vector3d center = hugeBounds
                ? new Vector3d(0.5 * bMin.x + 0.5 * bMax.x, 0.5 * bMin.y + 0.5 * bMax.y, 0.5 * bMin.z + 0.5 * bMax.z)
                : (bMin + 0.5 * span);
            double fullMaxExtent = hugeBounds ? 2.0 * maxExtent : maxExtent;
            double centerMag = MeshTangents.MaxAbs(center);
            Vector3d origin = (hugeBounds || (MathUtil.IsFinite(fullMaxExtent) && centerMag > 2.0 * fullMaxExtent)) ? center : Vector3d.Zero;
            int scaleExp = -MathUtil.FloorLog2(maxExtent) - (hugeBounds ? 1 : 0);

            // Build normalized working copies of low-poly and high-poly meshes via DMesh3Buffers (input meshes remain untouched).
            DMesh3 lowWork = BuildNormalizedCopy(
                lowCompact, origin, scaleExp, copyUvs: compactLowCornerUvs == null && lowCompact.UVs != null,
                cancel, cancelGate, ref cancelled, out _, out string? lowErr);
            if (Volatile.Read(ref cancelled) != 0)
                return Fail(MeshAttributeBakerStatus.Cancelled, "Operation cancelled.");
            if (lowErr != null)
                return Fail(MeshAttributeBakerStatus.InvalidInput, lowErr);

            CompactMeshBuffersDouble highCompact = DMesh3Buffers.ToCompactBuffersDouble(highInput, new MeshBufferExportOptions {
                IncludeNormals = true,
                IncludeUVs = wantPbr && highCornerUvsIn == null && highInput.HasVertexUVs,
                IncludeColors = false,
                IncludeFaceGroups = false,
                IncludeIdMaps = wantPbr,
                OmitUnusedVertices = true
            });
            if (CheckCancelled(cancel, cancelGate, ref cancelled))
                return Fail(MeshAttributeBakerStatus.Cancelled, "Operation cancelled.");
            DMesh3 highWork = BuildNormalizedCopy(
                highCompact, origin, scaleExp, copyUvs: wantPbr && highCornerUvsIn == null && highCompact.UVs != null,
                cancel, cancelGate, ref cancelled, out Vector3d[] highWorkNormals, out string? highErr);
            if (Volatile.Read(ref cancelled) != 0)
                return Fail(MeshAttributeBakerStatus.Cancelled, "Operation cancelled.");
            if (highErr != null)
                return Fail(MeshAttributeBakerStatus.InvalidInput, highErr);

            // Remap optional per-corner UVs and per-triangle material IDs for high-poly PBR sampling.
            int numHighTris = highCompact.TriangleCount;
            Vector2d[]? compactHighCornerUvs = null;
            int[]? compactHighTriMats = null;
            if (wantPbr) {
                int[] highCompactToOrigTri = highCompact.CompactToMeshTriangleId!;
                if (highCornerUvsIn != null) {
                    compactHighCornerUvs = new Vector2d[3 * numHighTris];
                    for (int ct = 0; ct < numHighTris; ++ct) {
                        if ((ct & 255) == 0 && CheckCancelled(cancel, cancelGate, ref cancelled))
                            return Fail(MeshAttributeBakerStatus.Cancelled, "Operation cancelled.");
                        int origBase = 3 * highCompactToOrigTri[ct];
                        int dstBase = 3 * ct;
                        for (int k = 0; k < 3; ++k) {
                            Vector2d uv = highCornerUvsIn[origBase + k];
                            if (!MeshTangents.IsFinite(uv))
                                return Fail(MeshAttributeBakerStatus.InvalidInput, "HighPolyCornerUVs contains non-finite coordinates.");
                            compactHighCornerUvs[dstBase + k] = uv;
                        }
                    }
                }
                if (highTriMatIdsIn != null) {
                    compactHighTriMats = new int[numHighTris];
                    int matCount = sourceMats!.Count;
                    for (int ct = 0; ct < numHighTris; ++ct) {
                        int matIdx = highTriMatIdsIn[highCompactToOrigTri[ct]];
                        if (matIdx < 0 || matIdx >= matCount)
                            return Fail(MeshAttributeBakerStatus.InvalidInput, $"HighPolyTriangleMaterialIds[{highCompactToOrigTri[ct]}] = {matIdx} is out of range 0..{matCount - 1}.");
                        compactHighTriMats[ct] = matIdx;
                    }
                }
                if (compactHighCornerUvs == null && !highWork.HasVertexUVs) {
#pragma warning disable G3EXP007
                    for (int ct = 0; ct < numHighTris; ++ct) {
                        int matIdx = compactHighTriMats != null ? compactHighTriMats[ct] : 0;
                        BakeMaterial mat = sourceMats![matIdx];
                        bool needsUv = (wantBaseColor && mat.BaseColorTexture != null)
                                    || (wantMr && mat.MetallicRoughnessTexture != null)
                                    || (wantEmissive && mat.EmissiveTexture != null);
                        if (needsUv)
                            return Fail(MeshAttributeBakerStatus.InvalidInput, $"SourceMaterials[{matIdx}] uses a texture for a requested channel, but HighPoly has no vertex UVs or HighPolyCornerUVs.");
                    }
#pragma warning restore G3EXP007
                }
            }

            if (CheckCancelled(cancel, cancelGate, ref cancelled))
                return Fail(MeshAttributeBakerStatus.Cancelled, "Operation cancelled.");

            // Compute MikkTSpace tangents on the normalized low-poly mesh (reusing MeshTangents).
            var tangents = new MeshTangents(lowWork) {
                CornerUVs = compactLowCornerUvs,
                CornerNormals = compactLowCornerNormals,
                UvOrigin = UvOrigin,
                Parallel = Parallel,
                Cancel = cancel
            };
            if (!tangents.Compute()) {
                if (tangents.Status == MeshTangentsStatus.Cancelled)
                    return Fail(MeshAttributeBakerStatus.Cancelled, "Operation cancelled.");
                return Fail(MeshAttributeBakerStatus.InvalidInput, "Failed to compute low-poly tangents: " + tangents.Error);
            }

            // Build AABB tree over normalized high-poly mesh.
            var highTree = new DMeshAABBTree3(highWork, autoBuild: true);

            Vector3d workSpan = MeshTangents.ScalePow2(span, hugeBounds ? scaleExp + 1 : scaleExp);
            double workDiag = workSpan.Length;
            if (!(workDiag > 0.0) || !MathUtil.IsFinite(workDiag))
                workDiag = 1.0;

            bool wantGeom = wantTsNorm || wantOsNorm || wantAo || wantHeight || wantCurvature;
            bool useCage = CageOffset > 0.0;
            bool usePbrClosest = wantPbr && !useCage && !ForceRayMatchForPbr;
            bool separateGeomRays = wantGeom && usePbrClosest;
            bool lowHasSuppliedNormals = lowCornerNormalsIn != null || lowInput.HasVertexNormals;

            double cageOffsetLocal = MeshTangents.ScalePow2(CageOffset, scaleExp);
            if (!MathUtil.IsFinite(cageOffsetLocal))
                return Fail(MeshAttributeBakerStatus.InvalidInput, "Scaled CageOffset overflowed finite double precision.");
            double geomRayDistLocal;
            if (MaxRayDistance > 0.0) {
                geomRayDistLocal = MeshTangents.ScalePow2(MaxRayDistance, scaleExp);
            } else if (useCage) {
                geomRayDistLocal = 2.0 * cageOffsetLocal;
            } else {
                geomRayDistLocal = 0.25 * workDiag;
            }
            if (!MathUtil.IsFinite(geomRayDistLocal))
                return Fail(MeshAttributeBakerStatus.InvalidInput, "Scaled MaxRayDistance overflowed finite double precision.");

            double matchScale = usePbrClosest ? ComputeMatchScaleLocal(lowWork, numLowTris, workDiag) : workDiag;
            double maxRayDistLocal;
            double certainMatchDistLocal;
            if (MaxRayDistance > 0.0) {
                maxRayDistLocal = geomRayDistLocal;
                certainMatchDistLocal = geomRayDistLocal;
            } else if (usePbrClosest) {
                maxRayDistLocal = ComputeAutoMatchDistanceLocal(lowWork, numLowTris, highTree, matchScale, out certainMatchDistLocal);
            } else {
                maxRayDistLocal = geomRayDistLocal;
                certainMatchDistLocal = geomRayDistLocal;
            }
            if (!MathUtil.IsFinite(maxRayDistLocal) || !MathUtil.IsFinite(certainMatchDistLocal))
                return Fail(MeshAttributeBakerStatus.InvalidInput, "Scaled MaxRayDistance overflowed finite double precision.");
            bool allowSecondSearch = usePbrClosest && MaxRayDistance == 0.0;
            double secondSearchDistLocal = allowSecondSearch ? SecondSearchScaleFactor * matchScale : 0.0;
            double effectiveMaxMatchDistWorld = MeshTangents.ScalePow2(maxRayDistLocal, -scaleExp);
            double effectiveCertainMatchDistWorld = MeshTangents.ScalePow2(certainMatchDistLocal, -scaleExp);
            double geomRayDistWorld = MeshTangents.ScalePow2(geomRayDistLocal, -scaleExp);
            double layerDistLocal = 0.0;
#pragma warning disable G3EXP007
            if (usePbrClosest && sourceMats != null && !HasOnlyUniformSingleMaterial(sourceMats)) {
                double baseLayerDist = LayerSearchScaleFactor * matchScale;
                layerDistLocal = MaxRayDistance > 0.0 ? Math.Min(maxRayDistLocal, baseLayerDist) : baseLayerDist;
            }
#pragma warning restore G3EXP007
            DMeshAABBTree3? lowTree = layerDistLocal > 0.0 ? new DMeshAABBTree3(lowWork, autoBuild: true) : null;
            int conflictingMatTris = (wantPbr && compactHighTriMats != null && sourceMats!.Count > 1)
                ? CountConflictingMaterialTriangles(highWork, compactHighTriMats)
                : 0;
            double cageRayLimit = MaxRayDistance > 0.0 ? cageOffsetLocal + geomRayDistLocal : 2.0 * cageOffsetLocal;
            if (!MathUtil.IsFinite(cageRayLimit))
                return Fail(MeshAttributeBakerStatus.InvalidInput, "Scaled cage ray limit overflowed finite double precision.");
            double aoMaxDistLocal = AoMaxDistance > 0.0
                ? MeshTangents.ScalePow2(AoMaxDistance, scaleExp)
                : 0.5 * workDiag;
            if (!MathUtil.IsFinite(aoMaxDistLocal))
                return Fail(MeshAttributeBakerStatus.InvalidInput, "Scaled AoMaxDistance overflowed finite double precision.");
            if (wantAo && aoMaxDistLocal <= MinAoDistanceRelDiag * workDiag)
                return Fail(MeshAttributeBakerStatus.InvalidInput, "AoMaxDistance is too small relative to mesh extent.");
            double aoBiasLocal = Math.Min(1e-4 * workDiag, 1e-3 * aoMaxDistLocal);

            double worldAutoRange;
            if (HeightRange > 0.0) {
                worldAutoRange = HeightRange;
            } else if (CageOffset > 0.0 && MaxRayDistance == 0.0) {
                // Symmetric range [-CageOffset, +CageOffset] for default cage shoot distance 2 * CageOffset.
                worldAutoRange = CageOffset * HeightScale;
            } else {
                worldAutoRange = geomRayDistWorld * HeightScale;
            }
            lastAutoHeightRange = worldAutoRange > 0.0 && MathUtil.IsFinite(worldAutoRange) ? worldAutoRange : 1.0;

            // Precompute high-poly triangle normals (local per-triangle scaling) and signed mean curvature per vertex if requested.
            var highFaceNormals = new Vector3d[highWork.MaxTriangleID];
            for (int tid = 0; tid < highWork.MaxTriangleID; ++tid) {
                if ((tid & 255) == 0 && CheckCancelled(cancel, cancelGate, ref cancelled))
                    return Fail(MeshAttributeBakerStatus.Cancelled, "Operation cancelled.");
                if (!highWork.IsTriangle(tid))
                    continue;
                Index3i tv = highWork.GetTriangle(tid);
                Vector3d a = highWork.GetVertex(tv.a);
                Vector3d b = highWork.GetVertex(tv.b);
                Vector3d c = highWork.GetVertex(tv.c);
                highFaceNormals[tid] = MeshTangents.ComputeTriangleFaceNormal(a, b, c);
            }

            // Built by the first texel whose closest source triangle faces away (the other threads wait for it).
            var highNormalBounds = new Lazy<double[]>(() => highTree.BuildNormalBounds(highFaceNormals));

            double[]? highVertCurvature = null;
            if (wantCurvature) {
                highVertCurvature = ComputeVertexMeanCurvature(highWork, highFaceNormals, cancel, cancelGate, ref cancelled);
                if (Volatile.Read(ref cancelled) != 0)
                    return Fail(MeshAttributeBakerStatus.Cancelled, "Operation cancelled.");
            }

            // Resolve automatic PBR output resolution and gutter dilation before raster binning.
            int w = Width;
            int h = Height;
            if (wantPbr && (w == 0 || h == 0)) {
#pragma warning disable G3EXP007
                int autoRes = ComputeAutoResolution(highWork, compactHighCornerUvs, compactHighTriMats, sourceMats!, lowWork, tangents.ResolvedCornerUVs);
#pragma warning restore G3EXP007
                if (w == 0) w = autoRes;
                if (h == 0) h = autoRes;
            }
            long pixelCountLong = (long)w * (long)h;
            if (pixelCountLong > (long)MaxResolution * (long)MaxResolution)
                return Fail(MeshAttributeBakerStatus.InvalidInput, "Total pixel count exceeds MaxResolution * MaxResolution.");
            int pixelCount = (int)pixelCountLong;
            int effectiveDilation = DilationPixels < 0 ? Math.Max(4, w / 128) : DilationPixels;

            // Precompute deterministic cosine-weighted Fibonacci hemisphere samples for AO (zero RNG).
            Vector3d[]? aoLocalDirs = wantAo ? BuildCosineHemisphereSamples(AoSampleCount) : null;

            // Bin low-poly UV triangles into horizontal tiles (strictly ascending triangle IDs inside each tile).
            int tileCount = (h + TileHeight - 1) / TileHeight;
            var tileTris = new List<int>[tileCount];
            var rasterTris = new List<UvRasterTri>(numLowTris);
            var triPosA = new Vector3d[numLowTris];
            var triPosB = new Vector3d[numLowTris];
            var triPosC = new Vector3d[numLowTris];
            var triNormA = new Vector3d[numLowTris];
            var triNormB = new Vector3d[numLowTris];
            var triNormC = new Vector3d[numLowTris];
            Vector3d[]? lowFaceNormals = usePbrClosest ? new Vector3d[numLowTris] : null;
            var triTanA = new Vector4f[numLowTris];
            var triTanB = new Vector4f[numLowTris];
            var triTanC = new Vector4f[numLowTris];

            bool flipV = FlipV;
            bool wrapUvs = WrapUVs;
            int outOfUnitCount = 0;
            double lowWorkArea = 0.0;
            double totalLowArea2 = 0.0;
            double disagreeLowArea2 = 0.0;
            for (int tid = 0; tid < numLowTris; ++tid) {
                if ((tid & 255) == 0 && CheckCancelled(cancel, cancelGate, ref cancelled))
                    return Fail(MeshAttributeBakerStatus.Cancelled, "Operation cancelled.");
                Index3i tv = lowWork.GetTriangle(tid);
                Vector3d vA = lowWork.GetVertex(tv.a);
                Vector3d vB = lowWork.GetVertex(tv.b);
                Vector3d vC = lowWork.GetVertex(tv.c);
                triPosA[tid] = vA;
                triPosB[tid] = vB;
                triPosC[tid] = vC;
                if (lowFaceNormals != null)
                    lowFaceNormals[tid] = MeshTangents.ComputeTriangleFaceNormal(vA, vB, vC);
                int s0 = 3 * tid;
                triNormA[tid] = tangents.ResolvedCornerNormals[s0];
                triNormB[tid] = tangents.ResolvedCornerNormals[s0 + 1];
                triNormC[tid] = tangents.ResolvedCornerNormals[s0 + 2];
                if (wantCurvature || (lowFaceNormals != null && lowHasSuppliedNormals)) {
                    double triArea2 = (vB - vA).Cross(vC - vA).Length;
                    if (triArea2 > 0.0 && MathUtil.IsFinite(triArea2)) {
                        if (wantCurvature)
                            lowWorkArea += 0.5 * triArea2;
                        if (lowFaceNormals != null && lowHasSuppliedNormals) {
                            totalLowArea2 += triArea2;
                            if (lowFaceNormals[tid] != Vector3d.Zero) {
                                Vector3d avgSupplied = triNormA[tid] + triNormB[tid] + triNormC[tid];
                                if (lowFaceNormals[tid].Dot(avgSupplied) < 0.0)
                                    disagreeLowArea2 += triArea2;
                            }
                        }
                    }
                }
                triTanA[tid] = tangents.CornerTangents[s0];
                triTanB[tid] = tangents.CornerTangents[s0 + 1];
                triTanC[tid] = tangents.CornerTangents[s0 + 2];

                Vector2d u0 = tangents.ResolvedCornerUVs[s0];
                Vector2d u1 = tangents.ResolvedCornerUVs[s0 + 1];
                Vector2d u2 = tangents.ResolvedCornerUVs[s0 + 2];
                if (u0.x < 0.0 || u0.x > 1.0 || u0.y < 0.0 || u0.y > 1.0 ||
                    u1.x < 0.0 || u1.x > 1.0 || u1.y < 0.0 || u1.y > 1.0 ||
                    u2.x < 0.0 || u2.x > 1.0 || u2.y < 0.0 || u2.y > 1.0)
                    outOfUnitCount++;

                if (!wrapUvs) {
                    AddRasterTriangle(rasterTris, tileTris, tid, u0, u1, u2, w, h, flipV);
                } else {
                    double minU = Math.Min(u0.x, Math.Min(u1.x, u2.x));
                    double maxU = Math.Max(u0.x, Math.Max(u1.x, u2.x));
                    double minV = Math.Min(u0.y, Math.Min(u1.y, u2.y));
                    double maxV = Math.Max(u0.y, Math.Max(u1.y, u2.y));

                    double fMinU = Math.Floor(minU);
                    double fMaxU = Math.Floor(maxU);
                    if (maxU == fMaxU && maxU > minU)
                        fMaxU -= 1.0;
                    double fMinV = Math.Floor(minV);
                    double fMaxV = Math.Floor(maxV);
                    if (maxV == fMaxV && maxV > minV)
                        fMaxV -= 1.0;

                    double spanTilesU = fMaxU - fMinU + 1.0;
                    double spanTilesV = fMaxV - fMinV + 1.0;
                    if (!MathUtil.IsFinite(spanTilesU) || !MathUtil.IsFinite(spanTilesV) ||
                        spanTilesU > MaxWrapTilesPerAxis || spanTilesV > MaxWrapTilesPerAxis) {
                        // Extreme UV span: shift once by centroid tile to avoid runaway tile expansion.
                        double su = Math.Floor((u0.x + u1.x + u2.x) * (1.0 / 3.0));
                        double sv = Math.Floor((u0.y + u1.y + u2.y) * (1.0 / 3.0));
                        Vector2d shift = new Vector2d(su, sv);
                        AddRasterTriangle(rasterTris, tileTris, tid, u0 - shift, u1 - shift, u2 - shift, w, h, flipV);
                    } else {
                        int countU = (int)spanTilesU;
                        int countV = (int)spanTilesV;
                        for (int iu = 0; iu < countU; ++iu) {
                            double su = fMinU + iu;
                            for (int iv = 0; iv < countV; ++iv) {
                                double sv = fMinV + iv;
                                Vector2d shift = new Vector2d(su, sv);
                                AddRasterTriangle(rasterTris, tileTris, tid, u0 - shift, u1 - shift, u2 - shift, w, h, flipV);
                            }
                        }
                    }
                }
            }
            if (lowFaceNormals != null && lowHasSuppliedNormals && disagreeLowArea2 > 0.5 * totalLowArea2) {
                for (int tid = 0; tid < numLowTris; ++tid)
                    lowFaceNormals[tid] = -lowFaceNormals[tid];
            }
            double curvScale = (wantCurvature && lowWorkArea > 0.0 && MathUtil.IsFinite(lowWorkArea))
                ? Math.Sqrt(lowWorkArea / Math.PI)
                : 1.0;
            if (!(curvScale > 0.0) || !MathUtil.IsFinite(curvScale))
                curvScale = 1.0;

            // Allocate output buffers with deterministic neutral defaults.
            var coverage = new bool[pixelCount];
            var geomCoverage = separateGeomRays ? new bool[pixelCount] : coverage;
            var uncertain = wantPbr ? new bool[pixelCount] : Array.Empty<bool>();
            var filled = wantPbr ? new bool[pixelCount] : Array.Empty<bool>();
            var rasterized = new bool[pixelCount];
            var tsNormals = wantTsNorm ? new float[pixelCount * 3] : Array.Empty<float>();
            var osNormals = wantOsNorm ? new float[pixelCount * 3] : Array.Empty<float>();
            var aoBuf = wantAo ? new float[pixelCount] : Array.Empty<float>();
            var heightBuf = wantHeight ? new float[pixelCount] : Array.Empty<float>();
            var curvBuf = wantCurvature ? new float[pixelCount] : Array.Empty<float>();
            var baseColorBuf = wantBaseColor ? new float[pixelCount * 4] : Array.Empty<float>();
            var mrBuf = wantMr ? new float[pixelCount * 2] : Array.Empty<float>();
            var emissiveBuf = wantEmissive ? new float[pixelCount * 3] : Array.Empty<float>();
            var srcTriHit = wantPbr ? new byte[highWork.MaxTriangleID] : Array.Empty<byte>();

            if (wantTsNorm) {
                for (int i = 0; i < pixelCount; ++i)
                    tsNormals[3 * i + 2] = 1.0f;
            }
            if (wantOsNorm) {
                for (int i = 0; i < pixelCount; ++i)
                    osNormals[3 * i + 1] = 1.0f;
            }
            if (wantAo) {
                for (int i = 0; i < pixelCount; ++i)
                    aoBuf[i] = 1.0f;
            }
            if (wantMr) {
                for (int i = 0; i < pixelCount; ++i)
                    mrBuf[2 * i] = 1.0f;
            }

            var tileCovered = new int[tileCount];
            var tileUncertain = new int[tileCount];
            var tileFilled = new int[tileCount];
            var tileHits = new int[tileCount];
            var tileMisses = new int[tileCount];
            var tileOverlapTexels = new int[tileCount];
            var tileOverlapSamples = new int[tileCount];

            int ss = SuperSampling;
            double greenSign = NormalConvention == NormalMapConvention.DirectX ? -1.0 : 1.0;
            double heightMul = HeightScale;

            Action<int> processTile = tileIdx => {
                if (CheckCancelled(cancel, cancelGate, ref cancelled))
                    return;
                List<int>? list = tileTris[tileIdx];
                if (list == null || list.Count == 0)
                    return;

                int y0 = tileIdx * TileHeight;
                int y1 = Math.Min(h, y0 + TileHeight);
                int rows = y1 - y0;
                int localPixels = rows * w;
                int samplesPerAxis = ss;
                int samplesPerTexel = ss * ss;
                int localSampleCount = localPixels * samplesPerTexel;

                // Each tile holds its own winner buffers so parallel == serial bit-for-bit with zero locks.
                var winTri = new int[localSampleCount];
                var winW0 = new double[localSampleCount];
                var winW1 = new double[localSampleCount];
                var winW2 = new double[localSampleCount];
                var texelOverlap = new bool[localPixels];
                int overlapSamples = 0;
                for (int i = 0; i < localSampleCount; ++i)
                    winTri[i] = -1;

                for (int li = 0; li < list.Count; ++li) {
                    if ((li & 127) == 0 && CheckCancelled(cancel, cancelGate, ref cancelled))
                        return;
                    UvRasterTri rt = rasterTris[list[li]];
                    int tid = rt.Tid;
                    Vector2d p0 = rt.P0;
                    Vector2d p1 = rt.P1;
                    Vector2d p2 = rt.P2;

                    double area2 = EdgeFunction(p0, p1, p2);
                    if (area2 == 0.0 || !MathUtil.IsFinite(area2))
                        continue;

                    // Ensure CCW orientation locally for consistent top-left edge tie-breaking.
                    bool swapped = area2 < 0.0;
                    Vector2d a = p0;
                    Vector2d b = swapped ? p2 : p1;
                    Vector2d c = swapped ? p1 : p2;
                    double ccwArea2 = swapped ? -area2 : area2;
                    double invArea2 = 1.0 / ccwArea2;

                    bool tl0 = IsTopLeftEdge(a, b);
                    bool tl1 = IsTopLeftEdge(b, c);
                    bool tl2 = IsTopLeftEdge(c, a);

                    int xStart = Math.Max(0, MathUtil.FloorToIntSaturating(rt.MinX));
                    int xEnd = Math.Min(w - 1, MathUtil.FloorToIntSaturating(rt.MaxX));
                    int ryStart = Math.Max(y0, MathUtil.FloorToIntSaturating(rt.MinY));
                    int ryEnd = Math.Min(y1 - 1, MathUtil.FloorToIntSaturating(rt.MaxY));

                    for (int y = ryStart; y <= ryEnd; ++y) {
                        int localRow = (y - y0) * w;
                        for (int x = xStart; x <= xEnd; ++x) {
                            int localPix = localRow + x;
                            for (int sy = 0; sy < samplesPerAxis; ++sy) {
                                double py = y + (sy + 0.5) / samplesPerAxis;
                                for (int sx = 0; sx < samplesPerAxis; ++sx) {
                                    int sIdx = localPix * samplesPerTexel + sy * samplesPerAxis + sx;
                                    double px = x + (sx + 0.5) / samplesPerAxis;
                                    Vector2d sp = new Vector2d(px, py);

                                    double e0 = EdgeFunction(a, b, sp);
                                    if (e0 < 0.0 || (e0 == 0.0 && !tl0))
                                        continue;
                                    double e1 = EdgeFunction(b, c, sp);
                                    if (e1 < 0.0 || (e1 == 0.0 && !tl1))
                                        continue;
                                    double e2 = EdgeFunction(c, a, sp);
                                    if (e2 < 0.0 || (e2 == 0.0 && !tl2))
                                        continue;

                                    // Triangles are sorted ascending: first winner owns the sample deterministically; count overlaps.
                                    if (winTri[sIdx] >= 0) {
                                        overlapSamples++;
                                        texelOverlap[localPix] = true;
                                        continue;
                                    }

                                    double wa = e1 * invArea2;
                                    double wb = e2 * invArea2;
                                    double wc = e0 * invArea2;
                                    winTri[sIdx] = tid;
                                    winW0[sIdx] = wa;
                                    winW1[sIdx] = swapped ? wc : wb;
                                    winW2[sIdx] = swapped ? wb : wc;
                                }
                            }
                        }
                    }
                }

                int overlapTexels = 0;
                for (int i = 0; i < localPixels; ++i) {
                    if (texelOverlap[i])
                        overlapTexels++;
                }

                int covered = 0;
                int uncertainCount = 0;
                int filledCount = 0;
                int hits = 0;
                int misses = 0;
                List<LayerHit>? tileLayerHits = layerDistLocal > 0.0 ? new List<LayerHit>(8) : null;
                List<double>? tileBackHits = layerDistLocal > 0.0 ? new List<double>(4) : null;
                List<double>? tileLowLayerHits = layerDistLocal > 0.0 ? new List<double>(4) : null;

                for (int y = y0; y < y1; ++y) {
                    if (CheckCancelled(cancel, cancelGate, ref cancelled))
                        return;
                    int localRow = (y - y0) * w;
                    int globalRow = y * w;
                    for (int x = 0; x < w; ++x) {
                        int localPix = localRow + x;
                        int gPix = globalRow + x;

                        int texelPbrHits = 0;
                        int texelGeomHits = 0;
                        bool texelUncertain = false;
                        bool anyRaster = false;
                        Vector3d sumTs = Vector3d.Zero;
                        Vector3d sumOs = Vector3d.Zero;
                        double sumAo = 0.0;
                        double sumHeight = 0.0;
                        double sumCurv = 0.0;
                        Vector3d sumBcRgbPremul = Vector3d.Zero;
                        Vector3d sumBcRgbRaw = Vector3d.Zero;
                        double sumBcA = 0.0;
                        double sumRough = 0.0;
                        double sumMetal = 0.0;
                        Vector3d sumEm = Vector3d.Zero;

                        for (int s = 0; s < samplesPerTexel; ++s) {
                            int sIdx = localPix * samplesPerTexel + s;
                            int tid = winTri[sIdx];
                            if (tid < 0)
                                continue;
                            anyRaster = true;

                            double w0 = winW0[sIdx];
                            double w1 = winW1[sIdx];
                            double w2 = winW2[sIdx];

                            Vector3d pLow = w0 * triPosA[tid] + w1 * triPosB[tid] + w2 * triPosC[tid];
                            Vector3d nLow = MeshTangents.NormalizeSafe(w0 * triNormA[tid] + w1 * triNormB[tid] + w2 * triNormC[tid]);
                            if (nLow == Vector3d.Zero)
                                nLow = MeshTangents.NormalizeSafe((triPosB[tid] - triPosA[tid]).Cross(triPosC[tid] - triPosA[tid]));
                            if (nLow == Vector3d.Zero)
                                nLow = Vector3d.AxisY;

                            int pbrHitTid = DMesh3.InvalidID;
                            Vector3d pbrHw = Vector3d.Zero;
                            int geomHitTid = DMesh3.InvalidID;
                            double geomHitT = 0.0;
                            double geomSignedDistLocal = 0.0;
                            Vector3d geomHitOrigin = Vector3d.Zero;
                            Vector3d geomHitDir = Vector3d.Zero;

                            if (usePbrClosest) {
                                Vector3d matchNormal = lowFaceNormals![tid];
                                if (matchNormal == Vector3d.Zero)
                                    matchNormal = nLow;
                                pbrHitTid = FindClosestSourceTriangle(
                                    highWork, highTree, highFaceNormals, highNormalBounds, pLow, matchNormal, maxRayDistLocal, matchScale,
                                    out double hitDistLocal, out bool wrongSideWithSameFacingAlt);
                                if (pbrHitTid != DMesh3.InvalidID) {
                                    bool hasCustomBary = false;
                                    Vector3d customBary = Vector3d.Zero;
                                    bool layerUncertain = false;
                                    if (tileLayerHits != null) {
                                        ResolveOverlappingSourceLayers(
                                            highWork, highTree, highFaceNormals,
                                            lowWork, lowTree!, lowFaceNormals!, tid,
                                            compactHighCornerUvs, compactHighTriMats, sourceMats!,
                                            wantBaseColor, wantMr, wantEmissive,
                                            pLow, matchNormal, layerDistLocal, matchScale,
                                            tileLayerHits, tileBackHits!, tileLowLayerHits!,
                                            ref pbrHitTid, ref hitDistLocal,
                                            out hasCustomBary, out customBary, out layerUncertain);
                                    }
                                    if (hitDistLocal > certainMatchDistLocal || wrongSideWithSameFacingAlt || layerUncertain)
                                        texelUncertain = true;
                                    if (hasCustomBary) {
                                        pbrHw = customBary;
                                    } else {
                                        DistPoint3Triangle3 q = MeshQueries.TriangleDistance(highWork, pbrHitTid, pLow);
                                        Vector3d pbrHit = q.TriangleClosest;
                                        if (MeshTangents.IsFinite(q.TriangleBaryCoords)) {
                                            pbrHw = q.TriangleBaryCoords;
                                        } else {
                                            Index3i ph = highWork.GetTriangle(pbrHitTid);
                                            pbrHw = MeshAttributeTransfer.LocalBarycentric(pbrHit, highWork.GetVertex(ph.a), highWork.GetVertex(ph.b), highWork.GetVertex(ph.c), clamp: true);
                                        }
                                    }
                                }
                            }

                            if (!usePbrClosest || separateGeomRays) {
                                if (useCage) {
                                    Vector3d ro = pLow + cageOffsetLocal * nLow;
                                    Vector3d rd = -nLow;
                                    var ray = new Ray3d(ro, rd);
                                    int hId = highTree.FindNearestHitTriangle(ray, cageRayLimit);
                                    if (hId != DMesh3.InvalidID) {
                                        double rt = HitParameter(highWork, hId, ref ray);
                                        if (MathUtil.IsFinite(rt) && rt <= cageRayLimit) {
                                            geomHitTid = hId;
                                            geomHitT = rt;
                                            geomHitOrigin = ro;
                                            geomHitDir = rd;
                                            geomSignedDistLocal = cageOffsetLocal - rt;
                                        }
                                    }
                                } else {
                                    var rayOut = new Ray3d(pLow, nLow);
                                    var rayIn = new Ray3d(pLow, -nLow);
                                    int idOut = highTree.FindNearestHitTriangle(rayOut, geomRayDistLocal);
                                    int idIn = highTree.FindNearestHitTriangle(rayIn, geomRayDistLocal);
                                    double tOut = idOut != DMesh3.InvalidID ? HitParameter(highWork, idOut, ref rayOut) : double.MaxValue;
                                    double tIn = idIn != DMesh3.InvalidID ? HitParameter(highWork, idIn, ref rayIn) : double.MaxValue;
                                    bool validOut = idOut != DMesh3.InvalidID && MathUtil.IsFinite(tOut) && tOut <= geomRayDistLocal;
                                    bool validIn = idIn != DMesh3.InvalidID && MathUtil.IsFinite(tIn) && tIn <= geomRayDistLocal;

                                    if (validOut && (!validIn || tOut <= tIn)) {
                                        geomHitTid = idOut;
                                        geomHitT = tOut;
                                        geomHitOrigin = pLow;
                                        geomHitDir = nLow;
                                        geomSignedDistLocal = tOut;
                                    } else if (validIn) {
                                        geomHitTid = idIn;
                                        geomHitT = tIn;
                                        geomHitOrigin = pLow;
                                        geomHitDir = -nLow;
                                        geomSignedDistLocal = -tIn;
                                    }
                                }
                                if (!usePbrClosest && wantPbr && geomHitTid != DMesh3.InvalidID) {
                                    pbrHitTid = geomHitTid;
                                    Vector3d pHitRay = geomHitOrigin + geomHitT * geomHitDir;
                                    Index3i htvRay = highWork.GetTriangle(geomHitTid);
                                    pbrHw = MeshAttributeTransfer.LocalBarycentric(pHitRay, highWork.GetVertex(htvRay.a), highWork.GetVertex(htvRay.b), highWork.GetVertex(htvRay.c), clamp: true);
                                }
                            }

                            if (wantPbr) {
                                if (pbrHitTid != DMesh3.InvalidID) {
                                    hits++;
                                    texelPbrHits++;
                                    if (Volatile.Read(ref srcTriHit[pbrHitTid]) == 0)
                                        Volatile.Write(ref srcTriHit[pbrHitTid], 1);
                                    Index3i htv = highWork.GetTriangle(pbrHitTid);
                                    Vector2d suv;
                                    if (compactHighCornerUvs != null) {
                                        int sb = 3 * pbrHitTid;
                                        suv = pbrHw.x * compactHighCornerUvs[sb]
                                            + pbrHw.y * compactHighCornerUvs[sb + 1]
                                            + pbrHw.z * compactHighCornerUvs[sb + 2];
                                    } else if (highWork.HasVertexUVs) {
                                        suv = pbrHw.x * (Vector2d)highWork.GetVertexUV(htv.a)
                                            + pbrHw.y * (Vector2d)highWork.GetVertexUV(htv.b)
                                            + pbrHw.z * (Vector2d)highWork.GetVertexUV(htv.c);
                                    } else {
                                        suv = Vector2d.Zero;
                                    }
                                    int matIdx = compactHighTriMats != null ? compactHighTriMats[pbrHitTid] : 0;
#pragma warning disable G3EXP007
                                    EvaluateSourceMaterial(
                                        sourceMats![matIdx], suv, wantBaseColor, wantMr, wantEmissive,
                                        out Vector4d bc, out double rough, out double metal, out Vector3d em);
#pragma warning restore G3EXP007
                                    if (wantBaseColor) {
                                        sumBcRgbPremul += new Vector3d(bc.x * bc.w, bc.y * bc.w, bc.z * bc.w);
                                        sumBcRgbRaw += new Vector3d(bc.x, bc.y, bc.z);
                                        sumBcA += bc.w;
                                    }
                                    if (wantMr) {
                                        sumRough += rough;
                                        sumMetal += metal;
                                    }
                                    if (wantEmissive)
                                        sumEm += em;
                                } else {
                                    misses++;
                                }
                            }

                            if (wantGeom) {
                                if (geomHitTid != DMesh3.InvalidID) {
                                    if (!wantPbr)
                                        hits++;
                                    texelGeomHits++;
                                    Index3i htv = highWork.GetTriangle(geomHitTid);
                                    Vector3d pHit = geomHitOrigin + geomHitT * geomHitDir;
                                    Vector3d ha = highWork.GetVertex(htv.a);
                                    Vector3d hb = highWork.GetVertex(htv.b);
                                    Vector3d hc = highWork.GetVertex(htv.c);
                                    Vector3d hw = MeshAttributeTransfer.LocalBarycentric(pHit, ha, hb, hc, clamp: true);

                                    if (wantOsNorm || wantTsNorm || wantAo) {
                                        Vector3d nHigh = MeshTangents.NormalizeSafe(
                                            hw.x * highWorkNormals[htv.a] +
                                            hw.y * highWorkNormals[htv.b] +
                                            hw.z * highWorkNormals[htv.c]);
                                        if (nHigh == Vector3d.Zero)
                                            nHigh = highFaceNormals[geomHitTid];
                                        if (nHigh == Vector3d.Zero)
                                            nHigh = nLow;

                                        if (wantOsNorm)
                                            sumOs += nHigh;

                                        if (wantTsNorm) {
                                            Vector4f tfa = triTanA[tid];
                                            Vector4f tfb = triTanB[tid];
                                            Vector4f tfc = triTanC[tid];
                                            Vector3d tRaw = new Vector3d(
                                                w0 * tfa.x + w1 * tfb.x + w2 * tfc.x,
                                                w0 * tfa.y + w1 * tfb.y + w2 * tfc.y,
                                                w0 * tfa.z + w1 * tfb.z + w2 * tfc.z);
                                            Vector3d tLow = MeshTangents.ProjectOrthoNormalized(tRaw, nLow);
                                            if (tLow == Vector3d.Zero)
                                                tLow = MeshTangents.OrthonormalTangent(nLow);

                                            // Pick handedness sign from the dominant barycentric corner (ties break to lowest corner index).
                                            float bSign = tfa.w;
                                            if (w1 > w0 && w1 >= w2) bSign = tfb.w;
                                            else if (w2 > w0 && w2 > w1) bSign = tfc.w;
                                            Vector3d bLow = (bSign >= 0.0f ? 1.0 : -1.0) * nLow.Cross(tLow);

                                            double tsx = nHigh.Dot(tLow);
                                            double tsy = nHigh.Dot(bLow) * greenSign;
                                            double tsz = nHigh.Dot(nLow);
                                            Vector3d ts = MeshTangents.NormalizeSafe(new Vector3d(tsx, tsy, tsz));
                                            if (ts == Vector3d.Zero)
                                                ts = Vector3d.AxisZ;
                                            sumTs += ts;
                                        }

                                        if (wantAo && aoLocalDirs != null) {
                                            Vector3d uAxis = MeshTangents.OrthonormalTangent(nHigh);
                                            Vector3d vAxis = nHigh.Cross(uAxis);
                                            Vector3d aoOrigin = pHit + aoBiasLocal * nHigh;
                                            int occluded = 0;
                                            for (int ai = 0; ai < aoLocalDirs.Length; ++ai) {
                                                Vector3d l = aoLocalDirs[ai];
                                                Vector3d dir = MeshTangents.NormalizeSafe(l.x * uAxis + l.y * vAxis + l.z * nHigh);
                                                if (dir == Vector3d.Zero)
                                                    continue;
                                                var aoRay = new Ray3d(aoOrigin, dir);
                                                if (highTree.FindNearestHitTriangle(aoRay, aoMaxDistLocal) != DMesh3.InvalidID)
                                                    occluded++;
                                            }
                                            sumAo += 1.0 - (double)occluded / aoLocalDirs.Length;
                                        }
                                    }

                                    if (wantHeight)
                                        sumHeight += MeshTangents.ScalePow2(geomSignedDistLocal, -scaleExp) * heightMul;

                                    if (wantCurvature && highVertCurvature != null) {
                                        sumCurv += hw.x * highVertCurvature[htv.a]
                                                 + hw.y * highVertCurvature[htv.b]
                                                 + hw.z * highVertCurvature[htv.c];
                                    }
                                } else if (!wantPbr) {
                                    misses++;
                                }
                            }
                        }

                        if (anyRaster)
                            rasterized[gPix] = true;

                        bool texelFilled = false;
                        if (allowSecondSearch && anyRaster && texelPbrHits == 0) {
                            for (int s = 0; s < samplesPerTexel; ++s) {
                                int sIdx = localPix * samplesPerTexel + s;
                                int tid = winTri[sIdx];
                                if (tid < 0)
                                    continue;

                                double w0 = winW0[sIdx];
                                double w1 = winW1[sIdx];
                                double w2 = winW2[sIdx];

                                Vector3d pLow = w0 * triPosA[tid] + w1 * triPosB[tid] + w2 * triPosC[tid];
                                Vector3d matchNormal = lowFaceNormals![tid];
                                if (matchNormal == Vector3d.Zero) {
                                    matchNormal = MeshTangents.NormalizeSafe(w0 * triNormA[tid] + w1 * triNormB[tid] + w2 * triNormC[tid]);
                                    if (matchNormal == Vector3d.Zero)
                                        matchNormal = MeshTangents.NormalizeSafe((triPosB[tid] - triPosA[tid]).Cross(triPosC[tid] - triPosA[tid]));
                                    if (matchNormal == Vector3d.Zero)
                                        matchNormal = Vector3d.AxisY;
                                }

                                int pbrHitTid = FindClosestSourceTriangle(
                                    highWork, highTree, highFaceNormals, highNormalBounds, pLow, matchNormal, secondSearchDistLocal, matchScale,
                                    out _, out _);
                                if (pbrHitTid == DMesh3.InvalidID)
                                    continue;

                                DistPoint3Triangle3 q = MeshQueries.TriangleDistance(highWork, pbrHitTid, pLow);
                                Vector3d pbrHit = q.TriangleClosest;
                                Vector3d pbrHw;
                                if (MeshTangents.IsFinite(q.TriangleBaryCoords)) {
                                    pbrHw = q.TriangleBaryCoords;
                                } else {
                                    Index3i ph = highWork.GetTriangle(pbrHitTid);
                                    pbrHw = MeshAttributeTransfer.LocalBarycentric(
                                        pbrHit, highWork.GetVertex(ph.a), highWork.GetVertex(ph.b), highWork.GetVertex(ph.c), clamp: true);
                                }

                                texelPbrHits++;
                                texelFilled = true;
                                texelUncertain = true;

                                Index3i htv = highWork.GetTriangle(pbrHitTid);
                                Vector2d suv;
                                if (compactHighCornerUvs != null) {
                                    int sb = 3 * pbrHitTid;
                                    suv = pbrHw.x * compactHighCornerUvs[sb]
                                        + pbrHw.y * compactHighCornerUvs[sb + 1]
                                        + pbrHw.z * compactHighCornerUvs[sb + 2];
                                } else if (highWork.HasVertexUVs) {
                                    suv = pbrHw.x * (Vector2d)highWork.GetVertexUV(htv.a)
                                        + pbrHw.y * (Vector2d)highWork.GetVertexUV(htv.b)
                                        + pbrHw.z * (Vector2d)highWork.GetVertexUV(htv.c);
                                } else {
                                    suv = Vector2d.Zero;
                                }
                                int matIdx = compactHighTriMats != null ? compactHighTriMats[pbrHitTid] : 0;
#pragma warning disable G3EXP007
                                EvaluateSourceMaterial(
                                    sourceMats![matIdx], suv, wantBaseColor, wantMr, wantEmissive,
                                    out Vector4d bc, out double rough, out double metal, out Vector3d em);
#pragma warning restore G3EXP007
                                if (wantBaseColor) {
                                    sumBcRgbPremul += new Vector3d(bc.x * bc.w, bc.y * bc.w, bc.z * bc.w);
                                    sumBcRgbRaw += new Vector3d(bc.x, bc.y, bc.z);
                                    sumBcA += bc.w;
                                }
                                if (wantMr) {
                                    sumRough += rough;
                                    sumMetal += metal;
                                }
                                if (wantEmissive)
                                    sumEm += em;
                            }
                        }

                        if (wantPbr && texelPbrHits > 0) {
                            if (texelFilled) {
                                filled[gPix] = true;
                                filledCount++;
                            }
                            if (texelUncertain) {
                                uncertain[gPix] = true;
                                uncertainCount++;
                            } else {
                                coverage[gPix] = true;
                                covered++;
                            }
                            double inv = 1.0 / texelPbrHits;
                            if (wantBaseColor) {
                                int bi = 4 * gPix;
                                Vector3d rgb = sumBcA > 0.0 ? sumBcRgbPremul / sumBcA : sumBcRgbRaw * inv;
                                baseColorBuf[bi] = ClampToFiniteFloat(rgb.x);
                                baseColorBuf[bi + 1] = ClampToFiniteFloat(rgb.y);
                                baseColorBuf[bi + 2] = ClampToFiniteFloat(rgb.z);
                                baseColorBuf[bi + 3] = ClampToFiniteFloat(sumBcA * inv);
                            }
                            if (wantMr) {
                                int bi = 2 * gPix;
                                mrBuf[bi] = ClampToFiniteFloat(sumRough * inv);
                                mrBuf[bi + 1] = ClampToFiniteFloat(sumMetal * inv);
                            }
                            if (wantEmissive) {
                                int bi = 3 * gPix;
                                emissiveBuf[bi] = ClampToFiniteFloat(sumEm.x * inv);
                                emissiveBuf[bi + 1] = ClampToFiniteFloat(sumEm.y * inv);
                                emissiveBuf[bi + 2] = ClampToFiniteFloat(sumEm.z * inv);
                            }
                        }

                        if (wantGeom && texelGeomHits > 0) {
                            if (!wantPbr) {
                                coverage[gPix] = true;
                                covered++;
                            } else if (separateGeomRays) {
                                geomCoverage[gPix] = true;
                            }
                            double inv = 1.0 / texelGeomHits;
                            if (wantTsNorm) {
                                Vector3d n = MeshTangents.NormalizeSafe(sumTs);
                                if (n == Vector3d.Zero) n = Vector3d.AxisZ;
                                int bi = 3 * gPix;
                                tsNormals[bi] = (float)n.x;
                                tsNormals[bi + 1] = (float)n.y;
                                tsNormals[bi + 2] = (float)n.z;
                            }
                            if (wantOsNorm) {
                                Vector3d n = MeshTangents.NormalizeSafe(sumOs);
                                if (n == Vector3d.Zero) n = Vector3d.AxisY;
                                int bi = 3 * gPix;
                                osNormals[bi] = (float)n.x;
                                osNormals[bi + 1] = (float)n.y;
                                osNormals[bi + 2] = (float)n.z;
                            }
                            if (wantAo)
                                aoBuf[gPix] = ClampToFiniteFloat(sumAo * inv);
                            if (wantHeight)
                                heightBuf[gPix] = ClampToFiniteFloat(sumHeight * inv);
                            if (wantCurvature)
                                curvBuf[gPix] = ClampToFiniteFloat(sumCurv * inv * curvScale);
                        }
                    }
                }

                tileCovered[tileIdx] = covered;
                tileUncertain[tileIdx] = uncertainCount;
                tileFilled[tileIdx] = filledCount;
                tileHits[tileIdx] = hits;
                tileMisses[tileIdx] = misses;
                tileOverlapTexels[tileIdx] = overlapTexels;
                tileOverlapSamples[tileIdx] = overlapSamples;
            };

            if (Parallel && tileCount > 1)
                gParallel.ForRange(tileCount, processTile);
            else {
                for (int ti = 0; ti < tileCount; ++ti)
                    processTile(ti);
            }

            if (Volatile.Read(ref cancelled) != 0)
                return Fail(MeshAttributeBakerStatus.Cancelled, "Operation cancelled.");

            int totalCovered = 0;
            int totalUncertain = 0;
            int totalFilled = 0;
            int totalHits = 0;
            int totalMisses = 0;
            int totalOverlapTexels = 0;
            int totalOverlapSamples = 0;
            for (int ti = 0; ti < tileCount; ++ti) {
                totalCovered += tileCovered[ti];
                totalUncertain += tileUncertain[ti];
                totalFilled += tileFilled[ti];
                totalHits += tileHits[ti];
                totalMisses += tileMisses[ti];
                totalOverlapTexels += tileOverlapTexels[ti];
                totalOverlapSamples += tileOverlapSamples[ti];
            }

            var unmatched = new bool[pixelCount];
            int unmatchedCount = 0;
            for (int i = 0; i < pixelCount; ++i) {
                if (rasterized[i] && !coverage[i] && !(wantPbr && uncertain[i])) {
                    unmatched[i] = true;
                    unmatchedCount++;
                }
            }

            int unhitSrcCount = 0;
            if (wantPbr) {
                for (int tid = 0; tid < highWork.MaxTriangleID; ++tid) {
                    if (highWork.IsTriangle(tid) && srcTriHit[tid] == 0)
                        unhitSrcCount++;
                }
            }

            int dilatedCount = 0;
            int totalMatched = totalCovered + totalUncertain;
            int geomCoveredCount = 0;
            if (separateGeomRays) {
                for (int i = 0; i < pixelCount; ++i)
                    if (geomCoverage[i]) geomCoveredCount++;
                if (effectiveDilation > 0 && geomCoveredCount > 0 && geomCoveredCount < pixelCount) {
                    ApplyGutterDilation(
                        geomCoverage, null, w, h, effectiveDilation,
                        wantTsNorm ? tsNormals : null,
                        wantOsNorm ? osNormals : null,
                        wantAo ? aoBuf : null,
                        wantHeight ? heightBuf : null,
                        wantCurvature ? curvBuf : null,
                        null, null, null,
                        cancel, cancelGate, ref cancelled);
                    if (Volatile.Read(ref cancelled) != 0)
                        return Fail(MeshAttributeBakerStatus.Cancelled, "Operation cancelled.");
                }
                if (effectiveDilation > 0 && totalMatched > 0 && totalMatched < pixelCount) {
                    bool[] dilateSeed = coverage;
                    if (totalUncertain > 0) {
                        dilateSeed = new bool[pixelCount];
                        for (int i = 0; i < pixelCount; ++i)
                            dilateSeed[i] = coverage[i] || uncertain[i];
                    }
                    dilatedCount = ApplyGutterDilation(
                        dilateSeed, unmatched, w, h, effectiveDilation,
                        null, null, null, null, null,
                        wantBaseColor ? baseColorBuf : null,
                        wantMr ? mrBuf : null,
                        wantEmissive ? emissiveBuf : null,
                        cancel, cancelGate, ref cancelled);
                    if (Volatile.Read(ref cancelled) != 0)
                        return Fail(MeshAttributeBakerStatus.Cancelled, "Operation cancelled.");
                }
            } else if (effectiveDilation > 0 && totalMatched > 0 && totalMatched < pixelCount) {
                bool[] dilateSeed = coverage;
                if (wantPbr && totalUncertain > 0) {
                    dilateSeed = new bool[pixelCount];
                    for (int i = 0; i < pixelCount; ++i)
                        dilateSeed[i] = coverage[i] || uncertain[i];
                }
                dilatedCount = ApplyGutterDilation(
                    dilateSeed, wantPbr ? unmatched : null, w, h, effectiveDilation,
                    wantTsNorm ? tsNormals : null,
                    wantOsNorm ? osNormals : null,
                    wantAo ? aoBuf : null,
                    wantHeight ? heightBuf : null,
                    wantCurvature ? curvBuf : null,
                    wantBaseColor ? baseColorBuf : null,
                    wantMr ? mrBuf : null,
                    wantEmissive ? emissiveBuf : null,
                    cancel, cancelGate, ref cancelled);
                if (Volatile.Read(ref cancelled) != 0)
                    return Fail(MeshAttributeBakerStatus.Cancelled, "Operation cancelled.");
            }

            CoverageMask = coverage;
            RasterizedMask = rasterized;
            UncertainMask = uncertain;
            FilledMask = filled;
            UnmatchedMask = unmatched;
            TangentSpaceNormals = tsNormals;
            ObjectSpaceNormals = osNormals;
            AmbientOcclusion = aoBuf;
            SignedHeight = heightBuf;
            Curvature = curvBuf;
            BaseColor = baseColorBuf;
            MetallicRoughness = mrBuf;
            Emissive = emissiveBuf;
            EffectiveWidth = w;
            EffectiveHeight = h;
            EffectiveDilationPixels = effectiveDilation;
            EffectiveMaxMatchDistance = effectiveMaxMatchDistWorld;
            EffectiveCertainMatchDistance = effectiveCertainMatchDistWorld;
            CoveredTexelCount = totalCovered;
            UncertainTexelCount = totalUncertain;
            FilledTexelCount = totalFilled;
            UnmatchedTexelCount = unmatchedCount;
            UnhitSourceTriangleCount = unhitSrcCount;
            ConflictingMaterialTriangleCount = conflictingMatTris;
            HitCount = totalHits;
            MissCount = totalMisses;
            DilatedTexelCount = dilatedCount;
            OverlappingUvTexelCount = totalOverlapTexels;
            OverlappingUvSampleCount = totalOverlapSamples;
            OutOfUnitUvTriangleCount = outOfUnitCount;
            int rasterizedCount = totalCovered + totalUncertain + unmatchedCount;
            // Texels without a source are counted apart: colours by closest point (first search), geometric channels by their own rays
            int missingFirstSearch = wantPbr ? unmatchedCount + totalFilled : 0;
            int missingGeom = !wantPbr ? unmatchedCount : separateGeomRays ? rasterizedCount - geomCoveredCount : 0;
            Status = MeshAttributeBakerStatus.Success;
            Error = string.Empty;
            if (IsPartial(missingFirstSearch, rasterizedCount)) {
                Status = MeshAttributeBakerStatus.PartialSuccess;
                Error = string.Format(
                    CultureInfo.InvariantCulture,
                    "{0} of {1} rasterized texels ({2:0.0}%) had no first-search source match ({3} unmatched, {4} filled by second search).",
                    missingFirstSearch, rasterizedCount, 100.0 * missingFirstSearch / rasterizedCount, unmatchedCount, totalFilled);
            }
            if (IsPartial(missingGeom, rasterizedCount)) {
                Status = MeshAttributeBakerStatus.PartialSuccess;
                Error += (Error.Length > 0 ? " " : string.Empty) + string.Format(
                    CultureInfo.InvariantCulture,
                    "{0} of {1} rasterized texels ({2:0.0}%) had no ray hit in the geometric channels.",
                    missingGeom, rasterizedCount, 100.0 * missingGeom / rasterizedCount);
            }
            return true;
        }

        static bool IsPartial(int missing, int rasterized)
        {
            return rasterized > 0 && (long)missing * 100L >= (long)rasterized * PartialSuccessUnmatchedPercent;
        }

        /// <summary>Encodes a 3-channel unit normal buffer (<c>[-1, 1]</c>) into packed RGBA8 bytes.</summary>
        public static byte[] EncodeNormalRgba8(float[] rgb, int width, int height)
        {
            if (rgb == null) throw new ArgumentNullException(nameof(rgb));
            if (width < 1 || height < 1)
                throw new ArgumentOutOfRangeException(nameof(width), "Width and height must be positive.");
            long px = (long)width * height;
            if (px > int.MaxValue / 4)
                throw new ArgumentOutOfRangeException(nameof(width), "Image buffer size exceeds Int32 range.");
            if (rgb.Length < px * 3L)
                throw new ArgumentException("Normal buffer length does not match width * height * 3.");
            int count = (int)px;
            var rgba = new byte[count * 4];
            for (int i = 0; i < count; ++i) {
                int s = 3 * i;
                int d = 4 * i;
                rgba[d] = FloatToByte01(rgb[s] * 0.5 + 0.5);
                rgba[d + 1] = FloatToByte01(rgb[s + 1] * 0.5 + 0.5);
                rgba[d + 2] = FloatToByte01(rgb[s + 2] * 0.5 + 0.5);
                rgba[d + 3] = 255;
            }
            return rgba;
        }

        /// <summary>Encodes a single-channel float buffer linearly from <c>[minVal, maxVal]</c> into grayscale RGBA8 bytes.</summary>
        public static byte[] EncodeScalarRgba8(float[] values, int width, int height, double minVal, double maxVal)
        {
            if (values == null) throw new ArgumentNullException(nameof(values));
            if (width < 1 || height < 1)
                throw new ArgumentOutOfRangeException(nameof(width), "Width and height must be positive.");
            if (!MathUtil.IsFinite(minVal) || !MathUtil.IsFinite(maxVal))
                throw new ArgumentOutOfRangeException(nameof(minVal), "minVal and maxVal must be finite.");
            long px = (long)width * height;
            if (px > int.MaxValue / 4)
                throw new ArgumentOutOfRangeException(nameof(width), "Image buffer size exceeds Int32 range.");
            if (values.Length < px)
                throw new ArgumentException("Scalar buffer length does not match width * height.");

            double rawSpan = maxVal - minVal;
            bool useHalf = !MathUtil.IsFinite(rawSpan) || Math.Max(Math.Abs(minVal), Math.Abs(maxVal)) > 0.25 * double.MaxValue;
            double hMin = 0.5 * minVal;
            double denom = useHalf ? (0.5 * maxVal - hMin) : rawSpan;
            bool validSpan = denom > 0.0 && MathUtil.IsFinite(denom);

            int count = (int)px;
            var rgba = new byte[count * 4];
            for (int i = 0; i < count; ++i) {
                double v = values[i];
                double t;
                if (!validSpan || double.IsNaN(v)) {
                    t = 0.5;
                } else if (useHalf) {
                    t = (0.5 * v - hMin) / denom;
                } else {
                    t = (v - minVal) / denom;
                }
                byte b = FloatToByte01(t);
                int d = 4 * i;
                rgba[d] = b;
                rgba[d + 1] = b;
                rgba[d + 2] = b;
                rgba[d + 3] = 255;
            }
            return rgba;
        }

        /// <summary>Encodes <see cref="TangentSpaceNormals"/> into RGBA8 bytes.</summary>
        public byte[] EncodeTangentSpaceNormalsRgba8()
        {
            EnsureChannelReady(TangentSpaceNormals, BakeChannels.TangentSpaceNormal);
            return EncodeNormalRgba8(TangentSpaceNormals, EffectiveWidth, EffectiveHeight);
        }

        /// <summary>Encodes <see cref="ObjectSpaceNormals"/> into RGBA8 bytes.</summary>
        public byte[] EncodeObjectSpaceNormalsRgba8()
        {
            EnsureChannelReady(ObjectSpaceNormals, BakeChannels.ObjectSpaceNormal);
            return EncodeNormalRgba8(ObjectSpaceNormals, EffectiveWidth, EffectiveHeight);
        }

        /// <summary>Encodes <see cref="AmbientOcclusion"/> (<c>[0, 1]</c>) into grayscale RGBA8 bytes.</summary>
        public byte[] EncodeAoRgba8()
        {
            EnsureChannelReady(AmbientOcclusion, BakeChannels.AmbientOcclusion);
            return EncodeScalarRgba8(AmbientOcclusion, EffectiveWidth, EffectiveHeight, 0.0, 1.0);
        }

        /// <summary>Encodes <see cref="SignedHeight"/> linearly over <c>[-range, +range]</c> into grayscale RGBA8 bytes.</summary>
        public byte[] EncodeHeightRgba8()
        {
            EnsureChannelReady(SignedHeight, BakeChannels.SignedHeight);
            double r = HeightRange > 0.0 ? HeightRange : lastAutoHeightRange;
            return EncodeScalarRgba8(SignedHeight, EffectiveWidth, EffectiveHeight, -r, r);
        }

        /// <summary>Encodes <see cref="Curvature"/> linearly over <c>[-range, +range]</c> into grayscale RGBA8 bytes.</summary>
        public byte[] EncodeCurvatureRgba8(double range = 1.0)
        {
            EnsureChannelReady(Curvature, BakeChannels.Curvature);
            if (!MathUtil.IsFinite(range) || range <= 0.0)
                throw new ArgumentOutOfRangeException(nameof(range), "range must be finite and positive.");
            return EncodeScalarRgba8(Curvature, EffectiveWidth, EffectiveHeight, -range, range);
        }

        void EnsureChannelReady(float[] buf, BakeChannels ch)
        {
            if (Status != MeshAttributeBakerStatus.Success && Status != MeshAttributeBakerStatus.PartialSuccess)
                throw new InvalidOperationException("MeshAttributeBaker has no valid result (call Compute() first).");
            if (buf.Length == 0)
                throw new InvalidOperationException($"Channel {ch} was not baked.");
        }

        void ResetState()
        {
            Status = MeshAttributeBakerStatus.InvalidInput;
            Error = string.Empty;
            CoverageMask = Array.Empty<bool>();
            TangentSpaceNormals = Array.Empty<float>();
            ObjectSpaceNormals = Array.Empty<float>();
            AmbientOcclusion = Array.Empty<float>();
            SignedHeight = Array.Empty<float>();
            Curvature = Array.Empty<float>();
            CoveredTexelCount = 0;
            HitCount = 0;
            MissCount = 0;
            DilatedTexelCount = 0;
            OverlappingUvTexelCount = 0;
            OverlappingUvSampleCount = 0;
            OutOfUnitUvTriangleCount = 0;
            lastAutoHeightRange = 1.0;
            ResetPbrState();
        }

        readonly struct UvRasterTri
        {
            public readonly int Tid;
            public readonly Vector2d P0;
            public readonly Vector2d P1;
            public readonly Vector2d P2;
            public readonly double MinX;
            public readonly double MaxX;
            public readonly double MinY;
            public readonly double MaxY;

            public UvRasterTri(int tid, Vector2d p0, Vector2d p1, Vector2d p2, double minX, double maxX, double minY, double maxY)
            {
                Tid = tid;
                P0 = p0;
                P1 = p1;
                P2 = p2;
                MinX = minX;
                MaxX = maxX;
                MinY = minY;
                MaxY = maxY;
            }
        }

        static void AddRasterTriangle(
            List<UvRasterTri> rasterTris,
            List<int>[] tileTris,
            int tid,
            Vector2d u0,
            Vector2d u1,
            Vector2d u2,
            int w,
            int h,
            bool flipV)
        {
            Vector2d p0 = new Vector2d(u0.x * w, (flipV ? (1.0 - u0.y) : u0.y) * h);
            Vector2d p1 = new Vector2d(u1.x * w, (flipV ? (1.0 - u1.y) : u1.y) * h);
            Vector2d p2 = new Vector2d(u2.x * w, (flipV ? (1.0 - u2.y) : u2.y) * h);
            double minX = Math.Min(p0.x, Math.Min(p1.x, p2.x));
            double maxX = Math.Max(p0.x, Math.Max(p1.x, p2.x));
            double minY = Math.Min(p0.y, Math.Min(p1.y, p2.y));
            double maxY = Math.Max(p0.y, Math.Max(p1.y, p2.y));
            if (maxX < 0.0 || minX >= w || maxY < 0.0 || minY >= h)
                return;

            int rIdx = rasterTris.Count;
            rasterTris.Add(new UvRasterTri(tid, p0, p1, p2, minX, maxX, minY, maxY));

            int yStart = Math.Max(0, MathUtil.FloorToIntSaturating(minY));
            int yEnd = Math.Min(h - 1, MathUtil.FloorToIntSaturating(maxY));
            int t0 = yStart / TileHeight;
            int t1 = yEnd / TileHeight;
            for (int ti = t0; ti <= t1; ++ti) {
                List<int>? list = tileTris[ti];
                if (list == null)
                    tileTris[ti] = list = new List<int>(8);
                list.Add(rIdx);
            }
        }

        bool Fail(MeshAttributeBakerStatus status, string error)
        {
            ResetState();
            Status = status;
            Error = error;
            return false;
        }

        static float ClampToFiniteFloat(double value)
        {
            if (double.IsNaN(value)) return 0.0f;
            if (value >= float.MaxValue) return float.MaxValue;
            if (value <= -float.MaxValue) return -float.MaxValue;
            return (float)value;
        }

        static byte FloatToByte01(double x)
        {
            if (double.IsNaN(x) || x <= 0.0) return 0;
            if (x >= 1.0) return 255;
            int v = MathUtil.ToIntSaturating(x * 255.0 + 0.5);
            if (v < 0) return 0;
            if (v > 255) return 255;
            return (byte)v;
        }

        static double EdgeFunction(Vector2d a, Vector2d b, Vector2d p)
        {
            return (b.x - a.x) * (p.y - a.y) - (b.y - a.y) * (p.x - a.x);
        }

        static bool IsTopLeftEdge(Vector2d a, Vector2d b)
        {
            double dy = b.y - a.y;
            double dx = b.x - a.x;
            return dy < 0.0 || (dy == 0.0 && dx < 0.0);
        }

        // DMeshAABBTree3.FindNearestHitTriangle does not expose out t on master, so re-evaluate on the winning triangle.
        static double HitParameter(DMesh3 mesh, int tid, ref Ray3d ray)
        {
            Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
            mesh.GetTriVertices(tid, ref a, ref b, ref c);
            if (IntrRay3Triangle3.Intersects(ref ray, ref a, ref b, ref c, out double t))
                return t;
            return double.MaxValue;
        }

        static DMesh3 BuildNormalizedCopy(
            CompactMeshBuffersDouble src,
            Vector3d origin,
            int scaleExp,
            bool copyUvs,
            ProgressCancel? cancel,
            object cancelGate,
            ref int cancelled,
            out Vector3d[] outNormals,
            out string? error)
        {
            error = null;
            int nv = src.VertexCount;
            int nt = src.TriangleCount;
            if (nv <= 0 || nt <= 0) {
                outNormals = Array.Empty<Vector3d>();
                error = "Input mesh has no valid triangles.";
                return new DMesh3();
            }

            double[] srcPos = src.Positions;
            int[] srcIdx = src.Indices;
            float[]? srcNorm = src.Normals;
            bool hasNorm = srcNorm != null;
            double originMax = MeshTangents.MaxAbs(origin);

            var workPos = new double[3 * nv];
            var normVecs = new Vector3d[nv];
            for (int cv = 0; cv < nv; ++cv) {
                if ((cv & 255) == 0 && CheckCancelled(cancel, cancelGate, ref cancelled)) {
                    outNormals = Array.Empty<Vector3d>();
                    return new DMesh3();
                }
                int p3 = 3 * cv;
                Vector3d p = new Vector3d(srcPos[p3], srcPos[p3 + 1], srcPos[p3 + 2]);
                if (!MeshTangents.IsFinite(p)) {
                    outNormals = Array.Empty<Vector3d>();
                    error = "Input mesh contains non-finite vertex positions.";
                    return new DMesh3();
                }
                Vector3d wp;
                if (Math.Max(MeshTangents.MaxAbs(p), originMax) > 0.25 * double.MaxValue) {
                    Vector3d halfDiff = new Vector3d(0.5 * p.x - 0.5 * origin.x, 0.5 * p.y - 0.5 * origin.y, 0.5 * p.z - 0.5 * origin.z);
                    wp = MeshTangents.ScalePow2(halfDiff, scaleExp + 1);
                } else {
                    wp = MeshTangents.ScalePow2(p - origin, scaleExp);
                }
                if (!MeshTangents.IsFinite(wp)) {
                    outNormals = Array.Empty<Vector3d>();
                    error = "Normalized mesh coordinates overflowed finite double precision.";
                    return new DMesh3();
                }
                workPos[p3] = wp.x;
                workPos[p3 + 1] = wp.y;
                workPos[p3 + 2] = wp.z;

                if (hasNorm) {
                    float nx = srcNorm![p3], ny = srcNorm[p3 + 1], nz = srcNorm[p3 + 2];
                    if (!MathUtil.IsFinite(nx) || !MathUtil.IsFinite(ny) || !MathUtil.IsFinite(nz)) {
                        outNormals = Array.Empty<Vector3d>();
                        error = "Input mesh contains non-finite vertex normals.";
                        return new DMesh3();
                    }
                    normVecs[cv] = MeshTangents.NormalizeSafe(new Vector3d(nx, ny, nz));
                }
            }

            if (!hasNorm) {
                // Group auto-synthesized smooth normals by exact 3D position so split UV seams stay smooth
                // (explicit vertex normals on HasVertexNormals meshes are preserved untouched above).
                var vertAccum = new Vector3d[nv];
                var posAccum = new Dictionary<MeshTangents.PosKey, Vector3d>(nv);
                var vertPosKey = new MeshTangents.PosKey[nv];
                for (int cv = 0; cv < nv; ++cv)
                    vertPosKey[cv] = MeshTangents.PosKey.From(workPos, cv);

                for (int t = 0; t < nt; ++t) {
                    if ((t & 255) == 0 && CheckCancelled(cancel, cancelGate, ref cancelled)) {
                        outNormals = Array.Empty<Vector3d>();
                        return new DMesh3();
                    }
                    int ib = 3 * t;
                    int va = srcIdx[ib], vb = srcIdx[ib + 1], vc = srcIdx[ib + 2];
                    int pa = 3 * va, pb = 3 * vb, pc = 3 * vc;
                    Vector3d a = new Vector3d(workPos[pa], workPos[pa + 1], workPos[pa + 2]);
                    Vector3d b = new Vector3d(workPos[pb], workPos[pb + 1], workPos[pb + 2]);
                    Vector3d c = new Vector3d(workPos[pc], workPos[pc + 1], workPos[pc + 2]);
                    // Per-triangle local scaling prevents underflow/overflow on mixed-scale triangles.
                    Vector3d fn = MeshTangents.ComputeTriangleFaceNormal(a, b, c);
                    if (fn == Vector3d.Zero)
                        continue;
                    vertAccum[va] += fn;
                    vertAccum[vb] += fn;
                    vertAccum[vc] += fn;
                    AccumulatePosNormal(posAccum, vertPosKey[va], fn);
                    AccumulatePosNormal(posAccum, vertPosKey[vb], fn);
                    AccumulatePosNormal(posAccum, vertPosKey[vc], fn);
                }
                for (int cv = 0; cv < nv; ++cv) {
                    Vector3d pn = posAccum.TryGetValue(vertPosKey[cv], out Vector3d sumP)
                        ? MeshTangents.NormalizeSafe(sumP)
                        : Vector3d.Zero;
                    normVecs[cv] = pn != Vector3d.Zero ? pn : MeshTangents.NormalizeSafe(vertAccum[cv]);
                }
            }

            var workNormsF = new float[3 * nv];
            for (int cv = 0; cv < nv; ++cv) {
                int p3 = 3 * cv;
                Vector3d n = normVecs[cv];
                workNormsF[p3] = (float)n.x;
                workNormsF[p3 + 1] = (float)n.y;
                workNormsF[p3 + 2] = (float)n.z;
            }

            MeshBufferImportResult imported = DMesh3Buffers.FromIndexedTriangles(
                workPos,
                srcIdx,
                new MeshBufferImportOptions {
                    NonManifoldPolicy = NonManifoldPolicy.SplitVertices,
                    SplitHighValenceVertices = true,
                    SkipDegenerateTriangles = false,
                    RejectNonFinite = true
                },
                normals: workNormsF,
                uvs: copyUvs ? src.UVs : null);
            if (!imported.Succeeded || imported.Mesh == null || imported.Mesh.TriangleCount != nt) {
                outNormals = Array.Empty<Vector3d>();
                error = string.IsNullOrEmpty(imported.Error)
                    ? "Failed to build normalized working mesh via DMesh3Buffers."
                    : imported.Error;
                return new DMesh3();
            }

            DMesh3 dst = imported.Mesh;
            if (dst.MaxVertexID != normVecs.Length) {
                // Only possible if a vertex was split during import; sync double normals array to dst vertex IDs.
                var expanded = new Vector3d[dst.MaxVertexID];
                for (int v = 0; v < dst.MaxVertexID; ++v) {
                    if (!dst.IsVertex(v))
                        continue;
                    if (v < normVecs.Length) {
                        expanded[v] = normVecs[v];
                    } else {
                        Vector3f nf = dst.GetVertexNormal(v);
                        expanded[v] = MeshTangents.NormalizeSafe(new Vector3d(nf.x, nf.y, nf.z));
                    }
                }
                outNormals = expanded;
            } else {
                outNormals = normVecs;
            }
            return dst;
        }

        static void AccumulatePosNormal(Dictionary<MeshTangents.PosKey, Vector3d> map, MeshTangents.PosKey key, Vector3d fn)
        {
            if (map.TryGetValue(key, out Vector3d cur))
                map[key] = cur + fn;
            else
                map[key] = fn;
        }

        static double[] ComputeVertexMeanCurvature(
            DMesh3 mesh, Vector3d[] faceNormals, ProgressCancel? cancel, object cancelGate, ref int cancelled)
        {
            int nv = mesh.MaxVertexID;
            var curvSum = new double[nv];
            var areaSum = new double[nv];

            for (int tid = 0; tid < mesh.MaxTriangleID; ++tid) {
                if ((tid & 255) == 0 && CheckCancelled(cancel, cancelGate, ref cancelled))
                    return Array.Empty<double>();
                if (!mesh.IsTriangle(tid))
                    continue;
                Index3i tv = mesh.GetTriangle(tid);
                Vector3d a = mesh.GetVertex(tv.a);
                Vector3d b = mesh.GetVertex(tv.b);
                Vector3d c = mesh.GetVertex(tv.c);
                MeshTangents.ComputeSafeTriangleEdges(a, b, c, out Vector3d e01, out Vector3d e02, out _);
                double areaThird = e01.Cross(e02).Length * (1.0 / 6.0);
                if (!(areaThird > 0.0) || !MathUtil.IsFinite(areaThird))
                    continue;
                areaSum[tv.a] += areaThird;
                areaSum[tv.b] += areaThird;
                areaSum[tv.c] += areaThird;
            }

            for (int eid = 0; eid < mesh.MaxEdgeID; ++eid) {
                if ((eid & 255) == 0 && CheckCancelled(cancel, cancelGate, ref cancelled))
                    return Array.Empty<double>();
                if (!mesh.IsEdge(eid))
                    continue;
                Index2i et = mesh.GetEdgeT(eid);
                if (et.b == DMesh3.InvalidID)
                    continue;
                Index2i ev = mesh.GetEdgeV(eid);
                Vector3d p0 = mesh.GetVertex(ev.a);
                Vector3d p1 = mesh.GetVertex(ev.b);
                Vector3d edge = p1 - p0;
                double len = edge.Length;
                if (!(len > 0.0) || !MathUtil.IsFinite(len))
                    continue;
                Vector3d eDir = MeshTangents.NormalizeSafe(edge);
                if (eDir == Vector3d.Zero)
                    continue;

                Index3i ta = mesh.GetTriangle(et.a);
                bool aHasForward = HasDirectedEdge(ta, ev.a, ev.b);
                Vector3d n0 = aHasForward ? faceNormals[et.a] : faceNormals[et.b];
                Vector3d n1 = aHasForward ? faceNormals[et.b] : faceNormals[et.a];
                if (n0 == Vector3d.Zero || n1 == Vector3d.Zero)
                    continue;

                double signedSin = n0.Cross(n1).Dot(eDir);
                double cosA = n0.Dot(n1);
                double angle = CoreMath.Atan2(signedSin, cosA);
                double edgeContrib = 0.25 * len * angle;
                if (!MathUtil.IsFinite(edgeContrib))
                    continue;
                curvSum[ev.a] += edgeContrib;
                curvSum[ev.b] += edgeContrib;
            }

            var meanCurv = new double[nv];
            for (int v = 0; v < nv; ++v) {
                if (areaSum[v] > 0.0 && MathUtil.IsFinite(areaSum[v]) && MathUtil.IsFinite(curvSum[v])) {
                    double q = curvSum[v] / areaSum[v];
                    if (MathUtil.IsFinite(q))
                        meanCurv[v] = ClampToFiniteFloat(q);
                }
            }
            return meanCurv;
        }

        static bool HasDirectedEdge(Index3i tri, int u, int v)
        {
            return (tri.a == u && tri.b == v)
                || (tri.b == u && tri.c == v)
                || (tri.c == u && tri.a == v);
        }

        static Vector3d[] BuildCosineHemisphereSamples(int count)
        {
            var dirs = new Vector3d[count];
            for (int i = 0; i < count; ++i) {
                double u = (i + 0.5) / count;
                double r = Math.Sqrt(u);
                double z = Math.Sqrt(Math.Max(0.0, 1.0 - u));
                double frac = i * GoldenRatioFrac;
                frac -= Math.Floor(frac);
                double phi = frac * TwoPi;
                double x = r * CoreMath.Cos(phi);
                double y = r * CoreMath.Sin(phi);
                dirs[i] = MeshTangents.NormalizeSafe(new Vector3d(x, y, z));
            }
            return dirs;
        }

        static int ApplyGutterDilation(
            bool[] coverage,
            bool[]? blockFillMask,
            int w,
            int h,
            int passes,
            float[]? tsNormals,
            float[]? osNormals,
            float[]? aoBuf,
            float[]? heightBuf,
            float[]? curvBuf,
            float[]? baseColorBuf,
            float[]? mrBuf,
            float[]? emissiveBuf,
            ProgressCancel? cancel,
            object cancelGate,
            ref int cancelled)
        {
            int n = w * h;
            var filled = new bool[n];
            Array.Copy(coverage, filled, n);
            var seenPass = new int[n];
            for (int i = 0; i < n; ++i)
                seenPass[i] = -1;

            // Seed initial frontier with covered texels bordering at least one fillable unfilled 8-neighbor.
            var frontier = new List<int>();
            for (int y = 0; y < h; ++y) {
                if ((y & 63) == 0 && CheckCancelled(cancel, cancelGate, ref cancelled))
                    return 0;
                int row = y * w;
                for (int x = 0; x < w; ++x) {
                    int idx = row + x;
                    if (!filled[idx])
                        continue;
                    if (HasUnfilledNeighbor(filled, blockFillMask, x, y, w, h))
                        frontier.Add(idx);
                }
            }

            int totalDilated = 0;
            for (int p = 0; p < passes && frontier.Count > 0; ++p) {
                if (CheckCancelled(cancel, cancelGate, ref cancelled))
                    return totalDilated;

                var nextFrontier = new List<int>();
                for (int i = 0; i < frontier.Count; ++i) {
                    int idx = frontier[i];
                    int x = idx % w;
                    int y = idx / w;
                    for (int dy = -1; dy <= 1; ++dy) {
                        int ny = y + dy;
                        if (ny < 0 || ny >= h) continue;
                        int nrow = ny * w;
                        for (int dx = -1; dx <= 1; ++dx) {
                            if (dx == 0 && dy == 0) continue;
                            int nx = x + dx;
                            if (nx < 0 || nx >= w) continue;
                            int nIdx = nrow + nx;
                            if (filled[nIdx] || (blockFillMask != null && blockFillMask[nIdx]) || seenPass[nIdx] == p)
                                continue;
                            seenPass[nIdx] = p;
                            nextFrontier.Add(nIdx);
                        }
                    }
                }

                if (nextFrontier.Count == 0)
                    break;

                // Evaluate all new ring texels strictly from the previous pass (order-independent averages).
                int ringCount = nextFrontier.Count;
                float[]? ringTs = tsNormals != null ? new float[ringCount * 3] : null;
                float[]? ringOs = osNormals != null ? new float[ringCount * 3] : null;
                float[]? ringAo = aoBuf != null ? new float[ringCount] : null;
                float[]? ringHeight = heightBuf != null ? new float[ringCount] : null;
                float[]? ringCurv = curvBuf != null ? new float[ringCount] : null;
                float[]? ringBc = baseColorBuf != null ? new float[ringCount * 4] : null;
                float[]? ringMr = mrBuf != null ? new float[ringCount * 2] : null;
                float[]? ringEm = emissiveBuf != null ? new float[ringCount * 3] : null;

                for (int i = 0; i < ringCount; ++i) {
                    int nIdx = nextFrontier[i];
                    int nx = nIdx % w;
                    int ny = nIdx / w;
                    int cTs = 0, cOs = 0, cAo = 0, cH = 0, cC = 0, cBc = 0, cMr = 0, cEm = 0;
                    Vector3d sumTs = Vector3d.Zero;
                    Vector3d sumOs = Vector3d.Zero;
                    double sumAo = 0.0;
                    double sumH = 0.0;
                    double sumC = 0.0;
                    Vector3d sumBcPremul = Vector3d.Zero;
                    Vector3d sumBcRaw = Vector3d.Zero;
                    double sumBcA = 0.0;
                    double sumR = 0.0, sumM = 0.0;
                    Vector3d sumEm = Vector3d.Zero;

                    for (int dy = -1; dy <= 1; ++dy) {
                        int yy = ny + dy;
                        if (yy < 0 || yy >= h) continue;
                        int yrow = yy * w;
                        for (int dx = -1; dx <= 1; ++dx) {
                            if (dx == 0 && dy == 0) continue;
                            int xx = nx + dx;
                            if (xx < 0 || xx >= w) continue;
                            int srcIdx = yrow + xx;
                            if (!filled[srcIdx])
                                continue;
                            if (tsNormals != null) {
                                int bi = 3 * srcIdx;
                                float vx = tsNormals[bi], vy = tsNormals[bi + 1], vz = tsNormals[bi + 2];
                                if (MathUtil.IsFinite(vx) && MathUtil.IsFinite(vy) && MathUtil.IsFinite(vz)) {
                                    sumTs += new Vector3d(vx, vy, vz);
                                    cTs++;
                                }
                            }
                            if (osNormals != null) {
                                int bi = 3 * srcIdx;
                                float vx = osNormals[bi], vy = osNormals[bi + 1], vz = osNormals[bi + 2];
                                if (MathUtil.IsFinite(vx) && MathUtil.IsFinite(vy) && MathUtil.IsFinite(vz)) {
                                    sumOs += new Vector3d(vx, vy, vz);
                                    cOs++;
                                }
                            }
                            if (aoBuf != null && MathUtil.IsFinite(aoBuf[srcIdx])) {
                                sumAo += aoBuf[srcIdx];
                                cAo++;
                            }
                            if (heightBuf != null && MathUtil.IsFinite(heightBuf[srcIdx])) {
                                sumH += heightBuf[srcIdx];
                                cH++;
                            }
                            if (curvBuf != null && MathUtil.IsFinite(curvBuf[srcIdx])) {
                                sumC += curvBuf[srcIdx];
                                cC++;
                            }
                            if (baseColorBuf != null) {
                                int bi = 4 * srcIdx;
                                float cr = baseColorBuf[bi], cg = baseColorBuf[bi + 1], cb = baseColorBuf[bi + 2], ca = baseColorBuf[bi + 3];
                                if (MathUtil.IsFinite(cr) && MathUtil.IsFinite(cg) && MathUtil.IsFinite(cb) && MathUtil.IsFinite(ca)) {
                                    sumBcPremul += new Vector3d((double)cr * ca, (double)cg * ca, (double)cb * ca);
                                    sumBcRaw += new Vector3d(cr, cg, cb);
                                    sumBcA += ca;
                                    cBc++;
                                }
                            }
                            if (mrBuf != null) {
                                int bi = 2 * srcIdx;
                                float rv = mrBuf[bi], mv = mrBuf[bi + 1];
                                if (MathUtil.IsFinite(rv) && MathUtil.IsFinite(mv)) {
                                    sumR += rv;
                                    sumM += mv;
                                    cMr++;
                                }
                            }
                            if (emissiveBuf != null) {
                                int bi = 3 * srcIdx;
                                float er = emissiveBuf[bi], eg = emissiveBuf[bi + 1], eb = emissiveBuf[bi + 2];
                                if (MathUtil.IsFinite(er) && MathUtil.IsFinite(eg) && MathUtil.IsFinite(eb)) {
                                    sumEm += new Vector3d(er, eg, eb);
                                    cEm++;
                                }
                            }
                        }
                    }

                    if (ringTs != null) {
                        Vector3d u = cTs > 0 ? MeshTangents.NormalizeSafe(sumTs) : Vector3d.AxisZ;
                        if (u == Vector3d.Zero) u = Vector3d.AxisZ;
                        ringTs[3 * i] = (float)u.x;
                        ringTs[3 * i + 1] = (float)u.y;
                        ringTs[3 * i + 2] = (float)u.z;
                    }
                    if (ringOs != null) {
                        Vector3d u = cOs > 0 ? MeshTangents.NormalizeSafe(sumOs) : Vector3d.AxisY;
                        if (u == Vector3d.Zero) u = Vector3d.AxisY;
                        ringOs[3 * i] = (float)u.x;
                        ringOs[3 * i + 1] = (float)u.y;
                        ringOs[3 * i + 2] = (float)u.z;
                    }
                    if (ringAo != null) ringAo[i] = cAo > 0 ? ClampToFiniteFloat(sumAo / cAo) : 1.0f;
                    if (ringHeight != null) ringHeight[i] = cH > 0 ? ClampToFiniteFloat(sumH / cH) : 0.0f;
                    if (ringCurv != null) ringCurv[i] = cC > 0 ? ClampToFiniteFloat(sumC / cC) : 0.0f;
                    if (ringBc != null && cBc > 0) {
                        Vector3d rgb = sumBcA > 0.0 ? sumBcPremul / sumBcA : sumBcRaw / cBc;
                        ringBc[4 * i] = ClampToFiniteFloat(rgb.x);
                        ringBc[4 * i + 1] = ClampToFiniteFloat(rgb.y);
                        ringBc[4 * i + 2] = ClampToFiniteFloat(rgb.z);
                        ringBc[4 * i + 3] = ClampToFiniteFloat(sumBcA / cBc);
                    }
                    if (ringMr != null) {
                        ringMr[2 * i] = cMr > 0 ? ClampToFiniteFloat(sumR / cMr) : 1.0f;
                        ringMr[2 * i + 1] = cMr > 0 ? ClampToFiniteFloat(sumM / cMr) : 0.0f;
                    }
                    if (ringEm != null && cEm > 0) {
                        ringEm[3 * i] = ClampToFiniteFloat(sumEm.x / cEm);
                        ringEm[3 * i + 1] = ClampToFiniteFloat(sumEm.y / cEm);
                        ringEm[3 * i + 2] = ClampToFiniteFloat(sumEm.z / cEm);
                    }
                }

                for (int i = 0; i < ringCount; ++i) {
                    int nIdx = nextFrontier[i];
                    filled[nIdx] = true;
                    if (tsNormals != null && ringTs != null) {
                        int d = 3 * nIdx;
                        tsNormals[d] = ringTs[3 * i];
                        tsNormals[d + 1] = ringTs[3 * i + 1];
                        tsNormals[d + 2] = ringTs[3 * i + 2];
                    }
                    if (osNormals != null && ringOs != null) {
                        int d = 3 * nIdx;
                        osNormals[d] = ringOs[3 * i];
                        osNormals[d + 1] = ringOs[3 * i + 1];
                        osNormals[d + 2] = ringOs[3 * i + 2];
                    }
                    if (aoBuf != null && ringAo != null) aoBuf[nIdx] = ringAo[i];
                    if (heightBuf != null && ringHeight != null) heightBuf[nIdx] = ringHeight[i];
                    if (curvBuf != null && ringCurv != null) curvBuf[nIdx] = ringCurv[i];
                    if (baseColorBuf != null && ringBc != null) {
                        int d = 4 * nIdx;
                        baseColorBuf[d] = ringBc[4 * i];
                        baseColorBuf[d + 1] = ringBc[4 * i + 1];
                        baseColorBuf[d + 2] = ringBc[4 * i + 2];
                        baseColorBuf[d + 3] = ringBc[4 * i + 3];
                    }
                    if (mrBuf != null && ringMr != null) {
                        int d = 2 * nIdx;
                        mrBuf[d] = ringMr[2 * i];
                        mrBuf[d + 1] = ringMr[2 * i + 1];
                    }
                    if (emissiveBuf != null && ringEm != null) {
                        int d = 3 * nIdx;
                        emissiveBuf[d] = ringEm[3 * i];
                        emissiveBuf[d + 1] = ringEm[3 * i + 1];
                        emissiveBuf[d + 2] = ringEm[3 * i + 2];
                    }
                }

                totalDilated += ringCount;
                frontier = nextFrontier;
            }

            return totalDilated;
        }

        static bool HasUnfilledNeighbor(bool[] filled, bool[]? blockFillMask, int x, int y, int w, int h)
        {
            for (int dy = -1; dy <= 1; ++dy) {
                int ny = y + dy;
                if (ny < 0 || ny >= h) continue;
                int nrow = ny * w;
                for (int dx = -1; dx <= 1; ++dx) {
                    if (dx == 0 && dy == 0) continue;
                    int nx = x + dx;
                    if (nx < 0 || nx >= w) continue;
                    int nIdx = nrow + nx;
                    if (!filled[nIdx] && (blockFillMask == null || !blockFillMask[nIdx]))
                        return true;
                }
            }
            return false;
        }

        static bool CheckCancelled(ProgressCancel? cancel, object cancelGate, ref int cancelled)
        {
            if (cancel == null)
                return false;
            if (Volatile.Read(ref cancelled) != 0)
                return true;
            lock (cancelGate) {
                if (Volatile.Read(ref cancelled) != 0)
                    return true;
                if (cancel.Cancelled()) {
                    Volatile.Write(ref cancelled, 1);
                    return true;
                }
            }
            return false;
        }
    }
}
