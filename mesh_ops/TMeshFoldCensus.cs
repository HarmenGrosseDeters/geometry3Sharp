// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Globalization;
using System.Text;
using g3;

namespace gs
{
    /// <summary>
    /// Diagnostic of the folded quads of a rejected T-mesh candidate: numbers only (no coordinates), one record per folded quad.
    /// Used to find out what kind of patch folds on real input (issue #2535); read through QuadRemesher.TMeshFoldCensusJson.
    /// Record: [patch sides (half arcs), quads in the patch, normal spread of the patch's source triangles in degrees,
    /// patch compactness 16 area / perimeter^2 (1 = square), quad touches a patch boundary (0/1), patch boundary holds a feature arc (0/1),
    /// largest interior angle of the folded quad in degrees, shortest and longest quad edge in units of the target edge].
    /// </summary>
    internal static class TMeshFoldCensus
    {
        const int MaxRecords = 300;

        public static string Compute(int pass, DPolyMesh mesh, TMeshLayout layout, DMesh3 work, double targetEdge)
        {
            int P = layout.Patches.Count;
            var quadsOf = new int[P];
            var vertGroup = new int[mesh.VertexCount];
            var vertBoundary = new bool[mesh.VertexCount];
            for (int v = 0; v < vertGroup.Length; ++v) vertGroup[v] = -1;
            int nQuads = mesh.FaceCount, folds = 0, nonConvex = 0;
            for (int f = 0; f < mesh.FaceCount; ++f) {
                int g = mesh.GetFaceGroup(f);
                if (g >= 0 && g < P) quadsOf[g]++;
                foreach (int v in mesh.GetFace(f)) {
                    if (vertGroup[v] == -1) vertGroup[v] = g;
                    else if (vertGroup[v] != g) vertBoundary[v] = true;
                }
            }
            var foldPatches = new HashSet<int>();
            var sb = new StringBuilder();
            int records = 0;
            var spreadCache = new double[P];
            var spreadDone = new bool[P];
            for (int f = 0; f < mesh.FaceCount; ++f) {
                int[] fv = mesh.GetFace(f);
                if (fv.Length != 4) continue;
                var p = new Vector3d[4];
                for (int k = 0; k < 4; ++k) p[k] = mesh.GetVertex(fv[k]);
                if (!TMeshQuadrangulator.QuadFoldState(p[0], p[1], p[2], p[3], out Vector3d n, out bool diag, out bool nc)) continue;
                if (nc) nonConvex++;
                if (!diag) continue;
                folds++;
                int g = mesh.GetFaceGroup(f);
                foldPatches.Add(g);
                if (records >= MaxRecords || g < 0 || g >= P) continue;
                var patch = layout.Patches[g];
                if (!spreadDone[g]) { spreadCache[g] = NormalSpreadDegrees(work, patch.SourceTriangles); spreadDone[g] = true; }
                double perim = 0; bool feat = false;
                foreach (int ha in patch.HalfArcs) { var a = layout.Arcs[ha >> 1]; perim += a.Length; if (a.IsFeature) feat = true; }
                double compact = perim > 0 && patch.Area > 0 ? 16.0 * patch.Area / (perim * perim) : double.NaN;
                bool nearB = false;
                for (int k = 0; k < 4; ++k) if (vertBoundary[fv[k]]) nearB = true;
                double maxAng = 0, minE = double.MaxValue, maxE = 0;
                for (int k = 0; k < 4; ++k) {
                    Vector3d u = p[(k + 1) & 3] - p[k], v = p[(k + 3) & 3] - p[k];
                    double ang = Math.Atan2(n.Dot(u.Cross(v)), u.Dot(v)) * 180.0 / Math.PI;
                    if (ang < 0) ang += 360.0;
                    maxAng = Math.Max(maxAng, ang);
                    double e = u.Length / targetEdge; minE = Math.Min(minE, e); maxE = Math.Max(maxE, e);
                }
                if (records++ > 0) sb.Append(',');
                sb.Append('[').Append(patch.HalfArcs.Count).Append(',').Append(quadsOf[g]).Append(',')
                  .Append(F(spreadCache[g])).Append(',').Append(F(compact)).Append(',').Append(nearB ? 1 : 0).Append(',').Append(feat ? 1 : 0).Append(',')
                  .Append(F(maxAng)).Append(',').Append(F(minE)).Append(',').Append(F(maxE)).Append(']');
            }
            return "{\"pass\":" + pass + ",\"quads\":" + nQuads + ",\"folds\":" + folds + ",\"nonconvex\":" + nonConvex + ",\"patches\":" + P +
                   ",\"fold_patches\":" + foldPatches.Count + ",\"records\":[" + sb + "]}";
        }

        static string F(double d) => double.IsNaN(d) || double.IsInfinity(d) ? "null" : d.ToString("0.###", CultureInfo.InvariantCulture);

        static double NormalSpreadDegrees(DMesh3 work, int[] tris)
        {
            if (tris == null || tris.Length == 0) return double.NaN;
            Vector3d avg = Vector3d.Zero;
            foreach (int t in tris) avg += work.GetTriNormal(t) * work.GetTriArea(t);
            if (avg.LengthSquared < 1e-24) return 180.0;
            avg = avg.Normalized;
            double worst = 0;
            foreach (int t in tris) {
                double d = Math.Max(-1.0, Math.Min(1.0, work.GetTriNormal(t).Dot(avg)));
                worst = Math.Max(worst, Math.Acos(d) * 180.0 / Math.PI);
            }
            return worst;
        }
    }
}
