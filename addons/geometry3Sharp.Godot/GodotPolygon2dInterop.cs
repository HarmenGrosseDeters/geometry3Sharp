// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using Godot;

namespace g3
{
    /// <summary>
    /// Managed representation of a 2D polygon with optional hole rings for Godot 2D interop.
    /// </summary>
    public readonly struct GodotPolygonWithHoles
    {
        /// <summary>Outer boundary ring vertices.</summary>
        public Vector2[] Outer { get; }

        /// <summary>Inner hole rings (empty array when the polygon has no holes).</summary>
        public Vector2[][] Holes { get; }

        /// <summary>Construct a polygon-with-holes container.</summary>
        public GodotPolygonWithHoles(Vector2[] outer, Vector2[][]? holes = null)
        {
            Outer = outer ?? throw new ArgumentNullException(nameof(outer));
            Holes = holes ?? Array.Empty<Vector2[]>();
        }
    }

    /// <summary>
    /// Pure managed bidirectional conversions between geometry3Sharp 2D curve/polygon/path types
    /// (<see cref="Polygon2d"/>, <see cref="GeneralPolygon2d"/>, <see cref="PolyLine2d"/>,
    /// <see cref="Visibility2dResult"/>, <see cref="NavPathResult"/>) and Godot <see cref="Vector2"/> arrays.
    /// </summary>
    /// <remarks>
    /// When <c>flipY</c> is <c>true</c>, <c>Y</c> is negated after subtracting <c>originOffset.y</c> without
    /// reversing vertex order: vertex indices stay aligned, a Y-up CCW outer ring remains visually CCW in
    /// Godot's Y-down canvas (numeric shoelace sign flips, matching Godot's <c>Geometry2D.IsPolygonClockwise</c>),
    /// and holes keep opposite winding to the outer ring. Passing <c>flipY = true</c> on the inverse conversion
    /// restores exact original vertex order and winding.
    /// </remarks>
    public static class GodotPolygon2dInterop
    {
        /// <summary>Convert a <see cref="Polygon2d"/> to a <see cref="Vector2"/> array.</summary>
        public static Vector2[] ToGodot(this Polygon2d polygon, bool flipY = false, Vector2d originOffset = default)
        {
            if (polygon == null)
                throw new ArgumentNullException(nameof(polygon));
            return ConvertToGodot(polygon.Vertices, flipY, originOffset, nameof(polygon));
        }

        /// <summary>Convert a <see cref="Vector2"/> array to a <see cref="Polygon2d"/>.</summary>
        public static Polygon2d ToPolygon2d(this IReadOnlyList<Vector2> points, bool flipY = false, Vector2d originOffset = default)
        {
            if (points == null)
                throw new ArgumentNullException(nameof(points));
            return new Polygon2d(ConvertToG3(points, flipY, originOffset, nameof(points)));
        }

        /// <summary>Convert a <see cref="GeneralPolygon2d"/> (outer ring + holes) to <see cref="GodotPolygonWithHoles"/>.</summary>
        public static GodotPolygonWithHoles ToGodot(this GeneralPolygon2d polygon, bool flipY = false, Vector2d originOffset = default)
        {
            if (polygon == null)
                throw new ArgumentNullException(nameof(polygon));
            if (polygon.Outer == null)
                throw new ArgumentException("GeneralPolygon2d.Outer is null.", nameof(polygon));

            Vector2[] outer = polygon.Outer.ToGodot(flipY, originOffset);
            int holeCount = polygon.Holes.Count;
            var holes = holeCount == 0 ? Array.Empty<Vector2[]>() : new Vector2[holeCount][];
            for (int i = 0; i < holeCount; ++i)
            {
                Polygon2d hole = polygon.Holes[i] ?? throw new ArgumentException($"GeneralPolygon2d.Holes[{i}] is null.", nameof(polygon));
                holes[i] = hole.ToGodot(flipY, originOffset);
            }
            return new GodotPolygonWithHoles(outer, holes);
        }

        /// <summary>
        /// Convert <see cref="GodotPolygonWithHoles"/> back to <see cref="GeneralPolygon2d"/>.
        /// Passes <paramref name="checkContainment"/> and <paramref name="checkOrientation"/> to
        /// <see cref="GeneralPolygon2d.AddHole(Polygon2d, bool, bool)"/>.
        /// </summary>
        public static GeneralPolygon2d ToGeneralPolygon2d(
            this GodotPolygonWithHoles polygon,
            bool flipY = false,
            Vector2d originOffset = default,
            bool checkContainment = true,
            bool checkOrientation = true)
        {
            if (polygon.Outer == null)
                throw new ArgumentException("GodotPolygonWithHoles.Outer is null.", nameof(polygon));

            var gp = new GeneralPolygon2d(polygon.Outer.ToPolygon2d(flipY, originOffset));
            if (polygon.Holes != null)
            {
                for (int i = 0; i < polygon.Holes.Length; ++i)
                {
                    if (polygon.Holes[i] == null)
                        throw new ArgumentException($"GodotPolygonWithHoles.Holes[{i}] is null.", nameof(polygon));
                    gp.AddHole(polygon.Holes[i].ToPolygon2d(flipY, originOffset), checkContainment, checkOrientation);
                }
            }
            return gp;
        }

        /// <summary>Convert a <see cref="PolyLine2d"/> to a <see cref="Vector2"/> array (preserving point order even when <paramref name="flipY"/> is <c>true</c>).</summary>
        public static Vector2[] ToGodot(this PolyLine2d polyline, bool flipY = false, Vector2d originOffset = default)
        {
            if (polyline == null)
                throw new ArgumentNullException(nameof(polyline));
            return ConvertToGodot(polyline.Vertices, flipY, originOffset, nameof(polyline));
        }

        /// <summary>Convert a <see cref="Vector2"/> array to a <see cref="PolyLine2d"/>.</summary>
        public static PolyLine2d ToPolyLine2d(this IReadOnlyList<Vector2> points, bool flipY = false, Vector2d originOffset = default)
        {
            if (points == null)
                throw new ArgumentNullException(nameof(points));
            return new PolyLine2d(ConvertToG3(points, flipY, originOffset, nameof(points)));
        }

        /// <summary>Convert a list of <see cref="Vector2d"/> points to a <see cref="Vector2"/> array.</summary>
        public static Vector2[] ToGodot(this IReadOnlyList<Vector2d> points, bool flipY = false, Vector2d originOffset = default)
        {
            if (points == null)
                throw new ArgumentNullException(nameof(points));
            return ConvertToGodot(points, flipY, originOffset, nameof(points));
        }

        /// <summary>
        /// Convert a successful <see cref="Visibility2dResult"/> polygon to a <see cref="Vector2"/> array.
        /// Throws <see cref="InvalidOperationException"/> when <see cref="Visibility2dResult.Ok"/> is <c>false</c>.
        /// </summary>
        public static Vector2[] ToGodot(this Visibility2dResult result, bool flipY = false, Vector2d originOffset = default)
        {
            if (result == null)
                throw new ArgumentNullException(nameof(result));
            if (!result.Ok || result.Polygon == null)
                throw new InvalidOperationException($"Visibility2d did not succeed (Status={result.Status}).");
            return result.Polygon.ToGodot(flipY, originOffset);
        }

        /// <summary>
        /// Convert a successful <see cref="NavPathResult"/> polyline to a <see cref="Vector2"/> array.
        /// Preserves start-to-end ordering. Throws <see cref="InvalidOperationException"/> when
        /// <see cref="NavPathResult.Ok"/> is <c>false</c>.
        /// </summary>
        public static Vector2[] ToGodot(this NavPathResult result, bool flipY = false, Vector2d originOffset = default)
        {
            if (result == null)
                throw new ArgumentNullException(nameof(result));
            if (!result.Ok)
                throw new InvalidOperationException($"NavMeshPath2d did not succeed (Status={result.Status}).");
            return ConvertToGodot(result.Path, flipY, originOffset, nameof(result));
        }

        static Vector2[] ConvertToGodot(IReadOnlyList<Vector2d> src, bool flipY, Vector2d originOffset, string paramName)
        {
            ValidateFinite(originOffset, nameof(originOffset));
            var dst = new Vector2[src.Count];
            for (int i = 0; i < src.Count; ++i)
            {
                Vector2d p = src[i];
                if (!p.IsFinite)
                    throw new ArgumentException($"{paramName}[{i}] is non-finite: {p}.", paramName);
                Vector2 pf = p.ToGodot(originOffset, flipY);
                if (!float.IsFinite(pf.X) || !float.IsFinite(pf.Y))
                    throw new ArgumentException($"{paramName}[{i}] overflows float after applying originOffset.", paramName);
                dst[i] = pf;
            }
            return dst;
        }

        static Vector2d[] ConvertToG3(IReadOnlyList<Vector2> src, bool flipY, Vector2d originOffset, string paramName)
        {
            ValidateFinite(originOffset, nameof(originOffset));
            var dst = new Vector2d[src.Count];
            for (int i = 0; i < src.Count; ++i)
            {
                Vector2 p = src[i];
                if (!float.IsFinite(p.X) || !float.IsFinite(p.Y))
                    throw new ArgumentException($"{paramName}[{i}] is non-finite: {p}.", paramName);
                Vector2d pd = p.ToG3d(originOffset, flipY);
                if (!pd.IsFinite)
                    throw new ArgumentException($"{paramName}[{i}] overflows double after adding originOffset.", paramName);
                dst[i] = pd;
            }
            return dst;
        }

        static void ValidateFinite(Vector2d v, string name)
        {
            if (!v.IsFinite)
                throw new ArgumentException($"{name} must be finite, got {v}.", name);
        }
    }
}
