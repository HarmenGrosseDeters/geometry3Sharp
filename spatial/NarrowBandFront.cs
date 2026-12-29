using System;
using System.Collections.Generic;
using System.Threading;

namespace g3
{
    /// <summary>
    /// The outward propagation of the narrow band of MeshScalarSamplingGrid and MeshWindingNumberGrid: from the samples at the surface
    /// the field is evaluated around every sample of the front until the iso contour is surrounded.
    /// </summary>
    internal static class NarrowBandFront
    {
        /// <summary>
        /// A crossing is every pair that is not strictly on one side of the iso value: a node exactly at the iso value is a crossing with a
        /// neighbour on either side and, with followPlateaus, with another node exactly at it, so a plateau of exact values (the plane of a
        /// hole in a symmetric mesh) is followed to its end. (Upstream tested strictly: the front stopped at such a node although the
        /// contour went on, and fill_spans filled the rows beyond it with values on the wrong side.) A NaN is no crossing.
        /// </summary>
        public static bool IsCrossing(float a, float b, float iso, bool followPlateaus)
        {
            bool crossing = (a <= iso && b >= iso) || (a >= iso && b <= iso);
            return crossing && (followPlateaus || a != b);
        }

        /// <summary>
        /// Two nodes both exactly at the iso value are followed (a plateau of exact values), except for an integer iso value: the winding number
        /// of a closed mesh is exactly 0 outside and 1 inside over whole regions, and following those would compute the whole grid (a fractional
        /// winding number is exact only on surfaces: it is harmonic away from the mesh, so constant over a volume only if constant everywhere).
        /// </summary>
        public static bool FollowPlateaus(float iso) => iso != Math.Floor(iso);


        /// <summary>
        /// Checks the 26 neighbours of each sample of the front, evaluates the field at those not known yet, and takes the ones across the
        /// iso value as the next front, until there are none. The front starts at the known samples of the grid (float.MaxValue: not
        /// known). Returns false if cancelF returned true.
        /// </summary>
        public static bool Propagate(DenseGrid3f grid, Vector3d origin, float dx, float iso, Func<Vector3d, double> fieldF,
                                     Func<bool> cancelF, bool debugPrint)
        {
            AxisAlignedBox3i bounds = grid.Bounds;
            bounds.Max -= Vector3i.One;
            bool follow_plateaus = FollowPlateaus(iso);

            // since we will be computing new values as necessary, we cannot use
            // the grid to track whether a voxel is 'new' or not.
            // So, using 3D bitmap instead - is updated at end of each pass.
            Bitmap3 bits = new Bitmap3(new Vector3i(grid.ni, grid.nj, grid.nk));
            List<Vector3i> cur_front = new List<Vector3i>();
            foreach (Vector3i ijk in grid.Indices()) {
                if (grid[ijk] != float.MaxValue) {
                    cur_front.Add(ijk);
                    bits[ijk] = true;
                }
            }
            if (cancelF())
                return false;

            // Unique set of 'new' voxels to compute in next iteration.
            HashSet<Vector3i> queue = new HashSet<Vector3i>();
            SpinLock queue_lock = new SpinLock();

            while (true) {
                if (cancelF())
                    return false;

                // can process front voxels in parallel
                bool abort = false;  int iter_count = 0;
                gParallel.ForEach(cur_front, (ijk) => {
                    Interlocked.Increment(ref iter_count);
                    if (iter_count % 100 == 0)
                        abort = cancelF();
                    if (abort)
                        return;

                    float val = grid[ijk];

                    // check 26-neighbours to see if we have a crossing in any direction
                    for (int k = 0; k < 26; ++k) {
                        Vector3i nijk = ijk + gIndices.GridOffsets26[k];
                        if (bounds.Contains(nijk) == false)
                            continue;
                        float val2 = grid[nijk];
                        if (val2 == float.MaxValue) {
                            Vector3d gx = new Vector3d((double)nijk.x * dx + origin[0], (double)nijk.y * dx + origin[1], (double)nijk.z * dx + origin[2]);
                            val2 = (float)fieldF(gx);
                            grid[nijk] = val2;
                        }
                        // this is a 'new' voxel this round: if we have an iso-crossing, add it to the front next round
                        if (bits[nijk] == false && IsCrossing(val, val2, iso, follow_plateaus)) {
                            bool taken = false;
                            queue_lock.Enter(ref taken);
                            queue.Add(nijk);
                            queue_lock.Exit();
                        }
                    }
                });
                if (debugPrint) System.Console.WriteLine("front has {0} voxels", queue.Count);
                if (queue.Count == 0)
                    return true;

                // update known-voxels list and create front for next iteration
                foreach (Vector3i idx in queue)
                    bits[idx] = true;
                cur_front.Clear();
                cur_front.AddRange(queue);
                queue.Clear();
            }
        }
    }
}
