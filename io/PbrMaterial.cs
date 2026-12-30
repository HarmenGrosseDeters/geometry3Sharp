// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
#nullable enable

using System;

namespace g3
{
    /// <summary>
    /// Alpha coverage mode of a glTF 2.0 PBR metallic-roughness material.
    /// </summary>
    public enum PbrAlphaMode
    {
        /// <summary> Fully opaque; alpha is ignored. </summary>
        Opaque = 0,
        /// <summary> Rendered as opaque where alpha is at or above <see cref="PbrMaterial.AlphaCutoff"/>, otherwise discarded. </summary>
        Mask = 1,
        /// <summary> Blended using the alpha value. </summary>
        Blend = 2
    }

    /// <summary>
    /// Raw encoded image payload (for example PNG or JPEG bytes) carried with a <see cref="PbrMaterial"/>
    /// for glTF/GLB round-trip without decoding image pixels in the core library.
    /// </summary>
    public sealed class PbrImageData
    {
        /// <summary> Raw encoded image bytes. Callers should treat this array as read-only after construction. </summary>
        public byte[] Bytes { get; }

        /// <summary> IANA media type of <see cref="Bytes"/> (for example <c>image/png</c> or <c>image/jpeg</c>). </summary>
        public string MimeType { get; }

        /// <summary> Optional glTF image name. </summary>
        public string Name { get; }

        /// <summary>
        /// Initialize an embedded image payload from raw encoded bytes and a media type.
        /// </summary>
        public PbrImageData(byte[] bytes, string mimeType, string name = "")
        {
            Bytes = bytes ?? throw new ArgumentNullException(nameof(bytes));
            MimeType = mimeType ?? throw new ArgumentNullException(nameof(mimeType));
            Name = name ?? string.Empty;
        }

        /// <summary>
        /// Create an independent copy of this image payload with its own byte array.
        /// </summary>
        public PbrImageData Clone()
        {
            return new PbrImageData((byte[])Bytes.Clone(), MimeType, Name);
        }
    }

    /// <summary>
    /// Physically-based metallic-roughness material matching the core glTF 2.0 material model
    /// (zero external dependencies). Defaults match the glTF 2.0 specification.
    /// </summary>
    public class PbrMaterial : GenericMaterial
    {
        /// <summary> Linear RGBA base color multiplier (default (1, 1, 1, 1)). </summary>
        public Vector4f BaseColorFactor { get; set; } = Vector4f.One;

        /// <summary> Metalness multiplier in [0, 1] (default 1.0). </summary>
        public float MetallicFactor { get; set; } = 1.0f;

        /// <summary> Roughness multiplier in [0, 1] (default 1.0). </summary>
        public float RoughnessFactor { get; set; } = 1.0f;

        /// <summary> Linear RGB emissive multiplier (default (0, 0, 0)). </summary>
        public Vector3f EmissiveFactor { get; set; } = Vector3f.Zero;

        /// <summary> Alpha coverage mode (default <see cref="PbrAlphaMode.Opaque"/>). </summary>
        public PbrAlphaMode AlphaMode { get; set; } = PbrAlphaMode.Opaque;

        /// <summary> Alpha threshold used when <see cref="AlphaMode"/> is <see cref="PbrAlphaMode.Mask"/> (default 0.5). </summary>
        public float AlphaCutoff { get; set; } = 0.5f;

        /// <summary> True if both front and back faces are rendered (default false). </summary>
        public bool DoubleSided { get; set; } = false;

        /// <summary> Optional base-color texture URI (external relative path). </summary>
        public string? BaseColorTextureUri { get; set; }

        /// <summary> Optional metallic-roughness texture URI (external relative path). </summary>
        public string? MetallicRoughnessTextureUri { get; set; }

        /// <summary> Optional tangent-space normal texture URI (external relative path). </summary>
        public string? NormalTextureUri { get; set; }

        /// <summary> Optional ambient occlusion texture URI (external relative path). </summary>
        public string? OcclusionTextureUri { get; set; }

        /// <summary> Optional emissive texture URI (external relative path). </summary>
        public string? EmissiveTextureUri { get; set; }

        /// <summary> Optional embedded raw base-color image bytes (do not set together with <see cref="BaseColorTextureUri"/>; <see cref="GLTFWriter"/> returns <c>WriterError</c>). </summary>
        public PbrImageData? BaseColorImage { get; set; }

        /// <summary> Optional embedded raw metallic-roughness image bytes (do not set together with <see cref="MetallicRoughnessTextureUri"/>; <see cref="GLTFWriter"/> returns <c>WriterError</c>). </summary>
        public PbrImageData? MetallicRoughnessImage { get; set; }

        /// <summary> Optional embedded raw tangent-space normal image bytes (do not set together with <see cref="NormalTextureUri"/>; <see cref="GLTFWriter"/> returns <c>WriterError</c>). </summary>
        public PbrImageData? NormalImage { get; set; }

        /// <summary> Optional embedded raw ambient occlusion image bytes (do not set together with <see cref="OcclusionTextureUri"/>; <see cref="GLTFWriter"/> returns <c>WriterError</c>). </summary>
        public PbrImageData? OcclusionImage { get; set; }

        /// <summary> Optional embedded raw emissive image bytes (do not set together with <see cref="EmissiveTextureUri"/>; <see cref="GLTFWriter"/> returns <c>WriterError</c>). </summary>
        public PbrImageData? EmissiveImage { get; set; }

        /// <summary>
        /// Initialize a PBR material with glTF 2.0 default parameters.
        /// </summary>
        public PbrMaterial()
        {
            Type = KnownMaterialTypes.glTF_PBR_Format;
            id = -1;
            name = string.Empty;
        }

        /// <summary> RGB diffuse color mapped to the XYZ components of <see cref="BaseColorFactor"/>. </summary>
        public override Vector3f DiffuseColor
        {
            get { return new Vector3f(BaseColorFactor.x, BaseColorFactor.y, BaseColorFactor.z); }
            set { BaseColorFactor = new Vector4f(value.x, value.y, value.z, BaseColorFactor.w); }
        }

        /// <summary> Opacity mapped to the W component of <see cref="BaseColorFactor"/>. </summary>
        public override float Alpha
        {
            get { return BaseColorFactor.w; }
            set { BaseColorFactor = new Vector4f(BaseColorFactor.x, BaseColorFactor.y, BaseColorFactor.z, value); }
        }

        /// <summary>
        /// Create an independent copy of this material with all properties, texture URIs, and embedded images preserved.
        /// </summary>
        public PbrMaterial Clone()
        {
            return new PbrMaterial
            {
                Type = Type,
                id = id,
                name = name,
                BaseColorFactor = BaseColorFactor,
                MetallicFactor = MetallicFactor,
                RoughnessFactor = RoughnessFactor,
                EmissiveFactor = EmissiveFactor,
                AlphaMode = AlphaMode,
                AlphaCutoff = AlphaCutoff,
                DoubleSided = DoubleSided,
                BaseColorTextureUri = BaseColorTextureUri,
                MetallicRoughnessTextureUri = MetallicRoughnessTextureUri,
                NormalTextureUri = NormalTextureUri,
                OcclusionTextureUri = OcclusionTextureUri,
                EmissiveTextureUri = EmissiveTextureUri,
                BaseColorImage = BaseColorImage?.Clone(),
                MetallicRoughnessImage = MetallicRoughnessImage?.Clone(),
                NormalImage = NormalImage?.Clone(),
                OcclusionImage = OcclusionImage?.Clone(),
                EmissiveImage = EmissiveImage?.Clone()
            };
        }
    }
}
