using System.Collections.Generic;
using g3;
using g3.Clipper2;

namespace g3.Examples
{
    /// <summary>
    /// Texture coordinates after a cut, with an ordinary boolean. If the picture lies flat and unstretched on the shape (also moved,
    /// scaled, rotated or sheared as a whole), its position is one affine formula of the point, so it holds for every vertex of the
    /// result, the new ones included. That is not enough for a bent or stretched picture (eg a deformed character), where different
    /// parts follow different formulas: then look up each new point in the old triangle mesh
    /// (<see cref="ConstrainedMesh2.TryLocate"/>) and interpolate that triangle's texture coordinates with its barycentric weights.
    /// </summary>
    public static class TexturedCutExample
    {
        /// <summary> The texture position of p for a picture stretched once over the box (0, 0) - (width, height). </summary>
        public static Vector2d TextureOf(Vector2d p, double width, double height) => new Vector2d(p.x / width, p.y / height);

        /// <summary> Cuts a hole out of an 8 x 4 crate and returns the outlines of what is left with their texture positions. </summary>
        public static List<(Vector2d Point, Vector2d Texture)> CutCrate()
        {
            var crate = new Polygon2d(new[] { new Vector2d(0, 0), new Vector2d(8, 0), new Vector2d(8, 4), new Vector2d(0, 4) });
            var bite = new Polygon2d(new[] { new Vector2d(6, 2), new Vector2d(10, 2), new Vector2d(10, 6), new Vector2d(6, 6) });
            Clipper2Result left = Clipper2Polygons.Difference(new[] { new GeneralPolygon2d(crate) }, new[] { new GeneralPolygon2d(bite) });
            var result = new List<(Vector2d, Vector2d)>();
            foreach (GeneralPolygon2d g in left.Polygons)
                foreach (Vector2d p in g.Outer.Vertices)
                    result.Add((p, TextureOf(p, 8, 4)));
            return result;
        }
    }
}
