using System;

namespace g3
{
    /// <summary>
    /// Crossings of the x-rows of a sampling grid with the triangles of a mesh: the signs of <see cref="MeshSignedDistanceGrid"/> and
    /// <see cref="CachingMeshSDF"/> come from them. Row (j,k) is the line through the samples (i,j,k).
    /// Whether a row crosses a triangle, and in which direction, comes from the same three orientation signs of the triangle projected
    /// along x. The signs are exact for the rounded corners, and a row through a projected edge or vertex counts as slightly beside it (simulation
    /// of simplicity), so the directions along a row of a closed mesh always add up to 0.
    /// From SDFGen by Christopher Batty (public domain, see MeshSignedDistanceGrid).
    /// </summary>
    internal static class GridRowCrossings
    {
        /// <summary>
        /// Adds the crossings to counts: counts(i,j,k) is the number of them in (i-1,i] x {j} x {k}; those before the grid go to i = 0,
        /// those behind it are left out. With direction, a crossing out of the mesh (the normal points along +x) counts -1.
        /// Returns early if cancelF returns true.
        /// </summary>
        internal static void Count(DMesh3 mesh, Vector3d origin, double dx, int ni, int nj, int nk, bool direction, bool parallel,
                                   Func<bool> cancelF, DenseGrid3i counts)
        {
            double invdx = 1.0 / dx;
            bool cancelled = false;

            // There are no grid-reads, only grid-writes, since we use atomic_incdec, it is always thread-safe
            Action<int> ProcessTriangleF = (tid) => {
                if (tid % 100 == 0 && cancelF() == true)
                    cancelled = true;
                if (cancelled) return;

                Vector3d xp = Vector3d.Zero, xq = Vector3d.Zero, xr = Vector3d.Zero;
                mesh.GetTriVertices(tid, ref xp, ref xq, ref xr);

                // real ijk coordinates of xp/xq/xr
                double fip = (xp.x - origin.x) * invdx, fjp = (xp.y - origin.y) * invdx, fkp = (xp.z - origin.z) * invdx;
                double fiq = (xq.x - origin.x) * invdx, fjq = (xq.y - origin.y) * invdx, fkq = (xq.z - origin.z) * invdx;
                double fir = (xr.x - origin.x) * invdx, fjr = (xr.y - origin.y) * invdx, fkr = (xr.z - origin.z) * invdx;

                // j/k integer bounds of triangle
                int j0 = MathUtil.Clamp(MathUtil.ToIntSaturating(Math.Ceiling(MathUtil.Min(fjp, fjq, fjr))), 0, nj - 1);
                int j1 = MathUtil.Clamp(MathUtil.FloorToIntSaturating(MathUtil.Max(fjp, fjq, fjr)), 0, nj - 1);
                int k0 = MathUtil.Clamp(MathUtil.ToIntSaturating(Math.Ceiling(MathUtil.Min(fkp, fkq, fkr))), 0, nk - 1);
                int k1 = MathUtil.Clamp(MathUtil.FloorToIntSaturating(MathUtil.Max(fkp, fkq, fkr)), 0, nk - 1);

                for (int k = k0; k <= k1; ++k) {
                    for (int j = j0; j <= j1; ++j) {
                        int side = PointInTriangle(j, k, fjp, fkp, fjq, fkq, fjr, fkr, out double a, out double b, out double c);
                        if (side == 0)
                            continue;
                        double fi = a * fip + b * fiq + c * fir; // intersection i coordinate
                        int i_interval = MathUtil.ToIntSaturating(Math.Ceiling(fi)); // intersection is in (i_interval-1,i_interval] (saturating, #804)
                        // (the direction from the projected sign, not from the normal: for a triangle seen edge-on the two can differ
                        // by rounding, and then the crossing into the mesh and the one out of it do not cancel)
                        if (i_interval < ni)
                            counts.atomic_incdec(Math.Max(i_interval, 0), j, k, direction && side < 0);
                    }
                }
            };

            if (parallel) {
                gParallel.ForEach(mesh.TriangleIndices(), ProcessTriangleF);
            } else {
                foreach (int tid in mesh.TriangleIndices())
                    ProcessTriangleF(tid);
            }
        }


        /// <summary>
        /// Goes through each x-row and makes the unsigned distances inside the mesh negative, from the counts of <see cref="Count"/>.
        /// Inside is a sum so far above 0 with direction, an odd one without. Returns early if cancelF returns true.
        /// </summary>
        internal static void NegateInside(DenseGrid3i counts, int ni, int nj, int nk, bool direction, bool parallel,
                                          Func<bool> cancelF, DenseGrid3f distances)
        {
            Func<int, bool> isInsideF = (count) => { return count % 2 == 1; };
            if (direction)
                isInsideF = (count) => { return count > 0; };

            if (parallel) {
                // can process each x-row in parallel
                AxisAlignedBox2i box = new AxisAlignedBox2i(0, 0, nj, nk);
                gParallel.ForEach(box.IndicesExclusive(), (vi) => {
                    if (cancelF())
                        return;

                    int j = vi.x, k = vi.y;
                    int total_count = 0;
                    for (int i = 0; i < ni; ++i) {
                        total_count += counts[i, j, k];
                        if (isInsideF(total_count)) { // if parity of intersections so far is odd,
                            distances[i, j, k] = -distances[i, j, k]; // we are inside the mesh
                        }
                    }
                });

            } else {

                for (int k = 0; k < nk; ++k) {
                    if (cancelF())
                        return;

                    for (int j = 0; j < nj; ++j) {
                        int total_count = 0;
                        for (int i = 0; i < ni; ++i) {
                            total_count += counts[i, j, k];
                            if (isInsideF(total_count)) { // if parity of intersections so far is odd,
                                distances[i, j, k] = -distances[i, j, k]; // we are inside the mesh
                            }
                        }
                    }
                }
            }
        }



        /// <summary>
        /// Twice the signed area of the triangle (0,0)-(x1,y1)-(x2,y2), positive if clockwise, and its exact sign; a zero area gets the sign
        /// of a slightly moved origin, and 0 only if the two points are the same. Swapping the points swaps the sign.
        /// </summary>
        internal static int Orientation(double x1, double y1, double x2, double y2, out double twice_signed_area)
        {
            twice_signed_area = y1 * x2 - x1 * y2;
            int sign = MathUtil.IsFinite(twice_signed_area)
                ? ExactPredicates.Orient2d(Vector2d.Zero, new Vector2d(x2, y2), new Vector2d(x1, y1))
                : (twice_signed_area > 0 ? 1 : (twice_signed_area < 0 ? -1 : 0));
            if (sign != 0) return sign;
            else if (y2 > y1) return 1;
            else if (y2 < y1) return -1;
            else if (x1 > x2) return 1;
            else if (x1 < x2) return -1;
            else return 0; // only true when x1==x2 and y1==y2
        }


        /// <summary>
        /// 0 if (x0,y0) is not in the triangle (x1,y1)-(x2,y2)-(x3,y3), else 1 if the triangle is clockwise and -1 if it is
        /// counter-clockwise; a,b,c are the barycentric coordinates then.
        /// </summary>
        internal static int PointInTriangle(double x0, double y0, double x1, double y1, double x2, double y2, double x3, double y3,
                                            out double a, out double b, out double c)
        {
            a = b = c = 0;
            x1 -= x0; x2 -= x0; x3 -= x0;
            y1 -= y0; y2 -= y0; y3 -= y0;
            int signa = Orientation(x2, y2, x3, y3, out a);
            if (signa == 0) return 0;
            if (Orientation(x3, y3, x1, y1, out b) != signa) return 0;
            if (Orientation(x1, y1, x2, y2, out c) != signa) return 0;
            // the rounded areas never have the wrong sign, but can be 0 where the exact ones are tiny
            double sum = a + b + c;
            if (sum != 0) {
                a /= sum;
                b /= sum;
                c /= sum;
            } else {        // seen edge-on, all three areas round to 0: any point of the triangle does
                a = b = c = 1.0 / 3;
            }
            return signa;
        }
    }
}
