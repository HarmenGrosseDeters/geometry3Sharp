using System;
using System.Collections.Generic;
using g3;

namespace gs
{
    /// <summary>
    /// MeshRobustRepair.WallsAcrossBodies (#3930): walls that lie in several bodies together, in none of them alone, and run against one of them at least. The file does not say whether such a wall is that of a hollow space
    /// across the joint of the bodies or a body inside out, so they are only counted.
    /// They are looked for at points just inside of them: all but MaxOutside of their area must lie in the bodies around, by the sum of the winding numbers (without their signs: some of the bodies can be inside
    /// out themselves), and no single body may have as much of it. What lies in the wall, eg a body that stands in the hollow space, is not around it. Serial, no random points.
    /// </summary>
    internal static class MeshRobustRepairWallsAcross
    {
        const int MaxWalls = 1000, MaxSamples = 128;
        const double MaxOutside = 0.01;
        // the points beside the wall, as a share of the way to the opposite wall
        const double Beside = 0.02;

        // a point beside the wall, and the area it stands for
        struct Sample { public Vector3d Point; public double Area; }

        /// <summary> the number of such walls in mesh (mostly 0, by the signs of the volumes alone) </summary>
        public static int Count(DMesh3 mesh, Func<bool> cancelF)
        {
            var comps = new MeshConnectedComponents(mesh);
            comps.FindConnectedT();
            if (comps.Count < 3)
                return 0;
            var boxes = new AxisAlignedBox3d[comps.Count];
            var volumes = new double[comps.Count];
            double[] sums = { 0, 0 };
            for (int i = 0; i < comps.Count; ++i) {
                boxes[i] = AxisAlignedBox3d.Empty;
                foreach (int t in comps[i].Indices)
                    boxes[i].Contain(mesh.GetTriBounds(t));
                Vector3d center = boxes[i].Center;
                volumes[i] = MeshMeasurements.VolumeArea(mesh, comps[i].Indices, v => mesh.GetVertex(v) - center).x;
                sums[volumes[i] < 0 ? 1 : 0] += Math.Abs(volumes[i]);
            }
            // (a wall that runs inward. In a file that is mostly inside out also one that runs outward: the walls have less volume than the bodies around them)
            bool insideOut = sums[1] > sums[0];
            var candidates = new List<int>();
            for (int i = 0; i < comps.Count; ++i)
                if ((volumes[i] < 0 || (insideOut && volumes[i] > 0)) && comps[i].Indices.Length >= 4 && boxes[i].Volume > 0)
                    candidates.Add(i);
            MeshRobustRepairHollows.larger_first(candidates, boxes);
            var trees = new Dictionary<int, DMeshAABBTree3>();
            Func<int, DMeshAABBTree3> treeOf = i => {
                if (trees.TryGetValue(i, out DMeshAABBTree3 tree) == false)
                    trees[i] = tree = new DMeshAABBTree3(new DSubmesh3(mesh, comps[i].Indices).SubMesh, true);
                return tree;
            };
            int found = 0;
            for (int k = 0; k < candidates.Count && k < MaxWalls && cancelF() == false; ++k) {
                int i = candidates[k];
                var around = new List<int>();
                AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
                bool against = false;
                for (int j = 0; j < comps.Count; ++j)
                    if (j != i && volumes[j] != 0 && boxes[j].Intersects(boxes[i]) && (boxes[i].Contains(boxes[j]) == false || lies_in(mesh, comps[j].Indices, treeOf(i)) == false)) {
                        against |= volumes[j] < 0 != volumes[i] < 0;
                        around.Add(j);
                        box.Contain(boxes[j]);
                    }
                if (against == false || around.Count < 2 || box.Contains(boxes[i]) == false)
                    continue;
                List<Sample> samples = samples_of(treeOf(i), volumes[i] < 0 ? -1 : 1);
                if (lies_across(samples, around, j => volumes[j] < 0 != volumes[i] < 0, boxes, treeOf))
                    ++found;
            }
            return found;
        }

        // do most of the triangles lie in the wall? (up to MaxSamples of them)
        static bool lies_in(DMesh3 mesh, int[] triangles, DMeshAABBTree3 wall)
        {
            int n = Math.Min(MaxSamples, triangles.Length), inside = 0;
            for (int i = 0; i < n; ++i)
                if (Math.Abs(wall.FastWindingNumber(mesh.GetTriCentroid(triangles[(int)((long)i * triangles.Length / n)]))) > 0.5)
                    ++inside;
            return 2 * inside > n;
        }

        // sign: of the wall's volume, so its normals point away from the space in it (1) or into it (-1)
        static List<Sample> samples_of(DMeshAABBTree3 wall, int sign)
        {
            DMesh3 m = wall.Mesh;
            var samples = new List<Sample>();
            int n = Math.Min(MaxSamples, m.TriangleCount);
            for (int i = 0; i < n; ++i) {
                int tid = (int)((long)i * m.TriangleCount / n);      // (a submesh: its ids have no gaps)
                Vector3d c = m.GetTriCentroid(tid), normal = m.GetTriNormal(tid);
                if (normal.LengthSquared < 0.5)
                    continue;
                var ray = new Ray3d(c, -sign * normal);
                wall.TriangleFilterF = t => t != tid;
                int hit = wall.FindNearestHitTriangle(ray);
                wall.TriangleFilterF = null;
                double way = hit == DMesh3.InvalidID ? 0 : MeshQueries.TriangleIntersection(m, hit, ray).RayParameter;
                if (way > 0)
                    samples.Add(new Sample { Point = c + Beside * way * ray.Direction, Area = m.GetTriArea(tid) });
            }
            return samples;
        }

        static bool lies_across(List<Sample> samples, List<int> around, Predicate<int> runsAgainst, AxisAlignedBox3d[] boxes, Func<int, DMeshAABBTree3> treeOf)
        {
            double all = 0, outside = 0;
            bool against = false;
            var outOf = new double[around.Count];
            foreach (Sample s in samples) {
                double sum = 0;
                for (int k = 0; k < around.Count; ++k) {
                    double w = boxes[around[k]].Contains(s.Point) ? Math.Abs(treeOf(around[k]).FastWindingNumber(s.Point)) : 0;
                    sum += w;
                    if (w < 0.5) outOf[k] += s.Area;
                }
                all += s.Area;
                if (sum < 0.5) outside += s.Area;
            }
            // (one that runs against none of the bodies it lies in is a part of them)
            for (int k = 0; k < around.Count; ++k)
                against |= runsAgainst(around[k]) && all - outOf[k] > MaxOutside * all;
            return all > 0 && against && outside <= MaxOutside * all && Array.TrueForAll(outOf, a => a > MaxOutside * all);
        }
    }
}
