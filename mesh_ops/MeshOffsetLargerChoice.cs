using System;
using System.Collections.Generic;
using g3;

namespace gs
{
    // Which offsets the option LargerCells is for (#3201): on 39 offsets of real models it was faster in every one without a part to repair, and saved nothing in most others
    public partial class MeshOffset
    {
        const int ChoiceSamples = 20000, ChoiceFinds = 3;
        const double ChoiceReach = 2, ChoiceOpposite = -0.7;      // (cells; cosine between the two normals)
        internal bool LargerDespiteThinParts;                     // (tests)

        /// <summary>
        /// Whether the offset is likely to have parts (or gaps) thinner than two cells, which the grid misses and the repair brings back. A wall (or, outwards, a gap) of the input between 2 |d| and that plus two
        /// cells leaves one. Nor are larger cells for an offset inwards that leaves nothing: the grid of one size has to show that in any case. Rays from points spread evenly over the surface, along the normal. A guess, that only decides on the grid: a wrong one costs time
        /// </summary>
        internal static bool LeavesThinParts(DMesh3 mesh, DMeshAABBTree3 tree, double d, double h, bool parallel)
        {
            var tris = new List<int>(mesh.TriangleCount);
            var upTo = new List<double>(mesh.TriangleCount);
            double area = 0, ad = Math.Abs(d);
            foreach (int t in mesh.TriangleIndices()) {
                double a = mesh.GetTriArea(t);
                if (!(a > 0)) continue;
                tris.Add(t); upTo.Add(area += a);
            }
            if (tris.Count == 0) return false;
            var thin = new bool[ChoiceSamples];
            var left = new bool[ChoiceSamples];     // the point of the offset over it is not nearer to another part of the surface
            Action<int> one = (i) => {
                int k = upTo.BinarySearch((i + 0.5) / ChoiceSamples * area);
                k = Math.Min(k < 0 ? ~k : k, tris.Count - 1);
                // (the R2 sequence: spread evenly without a random number)
                double u = i * 0.7548776662466927 % 1, v = i * 0.5698402909980532 % 1;
                if (u + v > 1) { u = 1 - u; v = 1 - v; }
                Vector3d a = mesh.GetTriVertex(tris[k], 0), n = mesh.GetTriNormal(tris[k]), dir = d > 0 ? n : -n;
                var ray = new Ray3d(a + u * (mesh.GetTriVertex(tris[k], 1) - a) + v * (mesh.GetTriVertex(tris[k], 2) - a) + 1e-7 * ad * dir, dir);
                int hit = tree.FindNearestHitTriangle(ray, 2 * ad + ChoiceReach * h);
                if (d < 0) left[i] = tree.FindNearestTriangle(ray.PointAt(ad), ad * (1 - 1e-6)) == DMesh3.InvalidID;
                if (hit == DMesh3.InvalidID || !(n.Dot(mesh.GetTriNormal(hit)) < ChoiceOpposite)) return;
                double wall = MeshQueries.TriangleIntersection(mesh, hit, ray).RayParameter;
                thin[i] = wall >= 2 * ad * (1 - 1e-6) && wall <= 2 * ad + ChoiceReach * h;
            };
            if (parallel) gParallel.ForEach(Interval1i.Range(ChoiceSamples), one);
            else for (int i = 0; i < ChoiceSamples; ++i) one(i);
            int found = 0, stay = 0;
            foreach (bool b in thin) if (b) ++found;
            foreach (bool b in left) if (b) ++stay;
            return found >= ChoiceFinds || (d < 0 && stay < ChoiceFinds);
        }
    }
}
