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
    /// largest interior angle of the folded quad in degrees, shortest and longest quad edge in units of the target edge,
    /// reflex corners of the patch (turn to the right of more than 5 degrees at an arc junction, in the tangent plane of the patch; -1 unknown),
    /// largest interior corner angle of the patch in degrees].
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
            var reflexCount = new int[P]; var maxInterior = new double[P]; var reflexDone = new bool[P];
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
                if (!reflexDone[g]) { PatchCorners(layout, patch, work, out reflexCount[g], out maxInterior[g]); reflexDone[g] = true; }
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
                  .Append(F(maxAng)).Append(',').Append(F(minE)).Append(',').Append(F(maxE)).Append(',').Append(reflexCount[g]).Append(',').Append(F(maxInterior[g])).Append(']');
            }
            return "{\"pass\":" + pass + ",\"quads\":" + nQuads + ",\"folds\":" + folds + ",\"nonconvex\":" + nonConvex + ",\"patches\":" + P +
                   ",\"fold_patches\":" + foldPatches.Count + ",\"records\":[" + sb + "]}";
        }

        static string F(double d) => double.IsNaN(d) || double.IsInfinity(d) ? "null" : d.ToString("0.###", CultureInfo.InvariantCulture);

        static Vector3d EndDir(TMeshArc a, bool atStart, bool reversed)
        {
            var pl = a.Polyline;
            if (pl == null || pl.Length < 2) return Vector3d.Zero;
            // direction of the half arc at its start or end, skipping repeated points
            bool fromFront = atStart != reversed; // the stored polyline runs V0 -> V1
            if (fromFront) {
                for (int i = 1; i < pl.Length; ++i) { Vector3d d = pl[i] - pl[0]; if (d.LengthSquared > 0) return reversed ? -d : d; }
            } else {
                int n = pl.Length;
                for (int i = n - 2; i >= 0; --i) { Vector3d d = pl[n - 1] - pl[i]; if (d.LengthSquared > 0) return reversed ? -d : d; }
            }
            return Vector3d.Zero;
        }

        /// <summary> reflex corner count (-1 when the arcs carry no polyline) and largest interior corner angle of a patch boundary </summary>
        static void PatchCorners(TMeshLayout layout, TMeshPatch patch, DMesh3 work, out int reflex, out double maxInterior)
        {
            reflex = -1; maxInterior = double.NaN;
            int n = patch.HalfArcs.Count;
            if (n < 2 || patch.SourceTriangles == null || patch.SourceTriangles.Length == 0) return;
            Vector3d nrm = Vector3d.Zero;
            foreach (int t in patch.SourceTriangles) nrm += work.GetTriNormal(t) * work.GetTriArea(t);
            if (nrm.LengthSquared < 1e-24) return;
            nrm = nrm.Normalized;
            var turns = new double[n];
            double sum = 0;
            for (int i = 0; i < n; ++i) {
                int h0 = patch.HalfArcs[i], h1 = patch.HalfArcs[(i + 1) % n];
                Vector3d a = EndDir(layout.Arcs[h0 >> 1], false, (h0 & 1) == 1), b = EndDir(layout.Arcs[h1 >> 1], true, (h1 & 1) == 1);
                if (a.LengthSquared == 0 || b.LengthSquared == 0) return;
                turns[i] = Math.Atan2(nrm.Dot(a.Cross(b)), a.Dot(b)) * 180.0 / Math.PI;
                sum += turns[i];
            }
            double sgn = sum < 0 ? -1.0 : 1.0; // the boundary may run clockwise about the normal: orient so that the net turn is a left turn
            reflex = 0; maxInterior = 0;
            for (int i = 0; i < n; ++i) {
                double turn = sgn * turns[i];
                if (turn < -5.0) reflex++;
                maxInterior = Math.Max(maxInterior, 180.0 - turn);
            }
        }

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
