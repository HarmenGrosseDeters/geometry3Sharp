using System;
using System.Collections.Generic;
using g3;

namespace gs
{
    /// <summary>
    /// MeshRobustRepair.HollowSpacesAcrossBodies (#3930): walls that lie in several bodies of the other orientation together, in none of them alone, and that the result has as hollow spaces. The file does not say
    /// whether such a wall is a hollow space across the joint of the bodies or a body inside out.
    /// The walls are looked for in the input, at points just inside of them: all but MaxOutside of their area must lie in the bodies around, by the sum of the winding numbers, and no single body may have as much
    /// of it. In the result the space beside the wall is asked: empty inside and solid outside. A shell in the box of the wall (eg what stands in the hollow space) is not around it. Serial, no random points.
    /// </summary>
    internal sealed class MeshRobustRepairHollowsAcross
    {
        const int MaxWalls = 1000, MaxSamples = 128;
        const double MaxOutside = 0.01;
        // the points beside the wall, as shares of the way to the opposite wall: what stands close to the wall hides the farther ones, a result of the grid moves the wall
        static readonly double[] Beside = { 1e-4, 0.02, 0.25 };

        // a point on the wall and the way from it to the opposite wall
        struct Sample { public Vector3d On, Across; public double Area; }

        public readonly List<string> Info = new List<string>();      // (run branch only)
        readonly List<List<Sample>> walls = new List<List<Sample>>();

        /// <summary> the walls of mesh; null if it has none (the common case, by the signs of the volumes alone) </summary>
        public static MeshRobustRepairHollowsAcross Find(DMesh3 mesh, Func<bool> cancelF)
        {
            var comps = new MeshConnectedComponents(mesh);
            comps.FindConnectedT();
            if (comps.Count < 3)
                return null;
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
            // (the walls have less volume than the bodies around them; in a file that is inside out they run outward)
            int sign = sums[1] <= sums[0] ? -1 : 1;
            var candidates = new List<int>();
            for (int i = 0; i < comps.Count; ++i)
                if (volumes[i] * sign > 0 && comps[i].Indices.Length >= 4 && boxes[i].Volume > 0)
                    candidates.Add(i);
            MeshRobustRepairHollows.larger_first(candidates, boxes);
            var trees = new Dictionary<int, DMeshAABBTree3>();
            Func<int, DMeshAABBTree3> treeOf = i => {
                if (trees.TryGetValue(i, out DMeshAABBTree3 tree) == false)
                    trees[i] = tree = new DMeshAABBTree3(new DSubmesh3(mesh, comps[i].Indices).SubMesh, true);
                return tree;
            };
            MeshRobustRepairHollowsAcross found = null;
            for (int k = 0; k < candidates.Count && k < MaxWalls && cancelF() == false; ++k) {
                int i = candidates[k];
                var around = new List<int>();
                AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
                for (int j = 0; j < comps.Count; ++j)
                    if (volumes[j] * sign < 0 && boxes[j].Intersects(boxes[i]) && boxes[i].Contains(boxes[j]) == false) {
                        around.Add(j);
                        box.Contain(boxes[j]);
                    }
                if (around.Count < 2 || box.Contains(boxes[i]) == false)
                    continue;
                List<Sample> samples = samples_of(treeOf(i), sign);
                if (lies_across(samples, around, boxes, treeOf)) {
                    (found ?? (found = new MeshRobustRepairHollowsAcross())).walls.Add(samples);
                    found.Info.Add(string.Format(System.Globalization.CultureInfo.InvariantCulture, "triangles {0} closed {1} volume share {2:E2} around {3} sign {4}", comps[i].Indices.Length, treeOf(i).Mesh.IsClosed(), Math.Abs(volumes[i]) / sums[sign < 0 ? 0 : 1], around.Count, sign));
                }
            }
            return found;
        }

        /// <summary> how many of the walls does result have as hollow spaces? </summary>
        public int CountKept(DMesh3 result)
        {
            var tree = new DMeshAABBTree3(result, true);
            Func<Vector3d, bool> solid = p => tree.FastWindingNumber(p) > 0.5;
            int kept = 0;
            foreach (List<Sample> wall in walls) {
                bool hollow = false;
                foreach (double share in Beside) {
                    double all = 0, open = 0;
                    foreach (Sample s in wall) {
                        all += s.Area;
                        if (solid(s.On + share * s.Across) == false && solid(s.On - share * s.Across))
                            open += s.Area;
                    }
                    hollow |= 2 * open > all;
                }
                if (hollow) ++kept;
            }
            return kept;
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
                    samples.Add(new Sample { On = c, Across = way * ray.Direction, Area = m.GetTriArea(tid) });
            }
            return samples;
        }

        static bool lies_across(List<Sample> samples, List<int> around, AxisAlignedBox3d[] boxes, Func<int, DMeshAABBTree3> treeOf)
        {
            double all = 0, outside = 0;
            var outOf = new double[around.Count];
            foreach (Sample s in samples) {
                Vector3d p = s.On + Beside[1] * s.Across;
                double sum = 0;
                for (int k = 0; k < around.Count; ++k) {
                    double w = boxes[around[k]].Contains(p) ? treeOf(around[k]).FastWindingNumber(p) : 0;
                    sum += w;
                    if (Math.Abs(w) < 0.5) outOf[k] += s.Area;
                }
                all += s.Area;
                if (Math.Abs(sum) < 0.5) outside += s.Area;
            }
            return all > 0 && outside <= MaxOutside * all && Array.TrueForAll(outOf, a => a > MaxOutside * all);
        }
    }
}
