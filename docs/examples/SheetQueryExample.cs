using System.Collections.Generic;
using System.Linq;
using g3;

namespace g3.Examples
{
    /// <summary>All heights of a surface over a plan point, each with its sheet.</summary>
    public static class SheetQueryExample
    {
        public static double[] Run()
        {
            // a strip that runs forward, back and forward again: an overhang
            var mesh = new DMesh3();
            foreach (var profile in new[] { new Vector2d(0, 0), new Vector2d(4, 1), new Vector2d(2, 2), new Vector2d(6, 3) }) {
                mesh.AppendVertex(new Vector3d(profile.x, 0, profile.y));
                mesh.AppendVertex(new Vector3d(profile.x, 4, profile.y));
            }
            for (int i = 0; i < 3; ++i) {
                mesh.AppendTriangle(2 * i, 2 * i + 2, 2 * i + 3);
                mesh.AppendTriangle(2 * i, 2 * i + 3, 2 * i + 1);
            }

            var query = new MeshSheetQuery2d(mesh);
            var hits = new List<SheetHit>();
            SheetQueryStatus status = query.Query(new Vector2d(3, 1), hits);
            if (status != SheetQueryStatus.Hit || query.SheetCount != 3 || !hits.Select(h => h.SheetId).SequenceEqual(new[] { 0, 1, 2 }))
                throw new System.InvalidOperationException("Expected one hit on each of three sheets");
            return hits.Select(h => h.Height).ToArray();
        }
    }
}
