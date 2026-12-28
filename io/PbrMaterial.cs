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

        /// <summary> Optional base-color texture URI or embedded image key. </summary>
        public string? BaseColorTextureUri { get; set; }

        /// <summary> Optional metallic-roughness texture URI or embedded image key. </summary>
        public string? MetallicRoughnessTextureUri { get; set; }

        /// <summary> Optional tangent-space normal texture URI or embedded image key. </summary>
        public string? NormalTextureUri { get; set; }

        /// <summary> Optional ambient occlusion texture URI or embedded image key. </summary>
        public string? OcclusionTextureUri { get; set; }

        /// <summary> Optional emissive texture URI or embedded image key. </summary>
        public string? EmissiveTextureUri { get; set; }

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
        /// Create an independent copy of this material with all properties and texture URIs preserved.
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
                EmissiveTextureUri = EmissiveTextureUri
            };
        }
    }
}
