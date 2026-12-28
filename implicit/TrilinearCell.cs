using System;
using System.Runtime.CompilerServices;

namespace g3
{
    /// <summary>
    /// The cell of a dense grid that holds a query point, and the trilinear interpolant in it: shared by
    /// <see cref="DenseGridTrilinearImplicit"/>, <see cref="CachingDenseGridTrilinearImplicit"/> and <see cref="CachingMeshSDFImplicit"/>,
    /// which differ only in where the eight corner values come from.
    /// </summary>
    internal struct TrilinearCell
    {
        /// <summary> lower corner of the cell; the values of a row are at x0 and at the next sample (the same one if the axis has only one) </summary>
        public int x0, y0, z0;
        /// <summary> upper corner of the cell (y0, z0 on an axis with one sample) </summary>
        public int y1, z1;
        // position in the cell, [0,1] on each axis
        double fAx, fAy, fAz;

        /// <summary>
        /// Find the cell of pt; false if pt is outside the sampled region. The max faces are inside: there the last cell is used.
        /// </summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static bool Find(in Vector3d pt, in Vector3d origin, double cellSize, int ni, int nj, int nk, out TrilinearCell cell)
        {
            cell = default;
            double gx = (pt.x - origin.x) / cellSize, gy = (pt.y - origin.y) / cellSize, gz = (pt.z - origin.z) / cellSize;

            // (points just below the origin are outside: truncation to int would round them up to cell 0)
            if (!OnAxis(ref gx, pt.x, origin.x, cellSize, ni) || !OnAxis(ref gy, pt.y, origin.y, cellSize, nj) || !OnAxis(ref gz, pt.z, origin.z, cellSize, nk))
                return false;

            // on a max face use the last cell, an axis with one sample has one plane
            cell.x0 = Math.Max(Math.Min(MathUtil.ToIntSaturating(gx), ni - 2), 0);
            cell.y0 = Math.Max(Math.Min(MathUtil.ToIntSaturating(gy), nj - 2), 0); cell.y1 = Math.Min(cell.y0 + 1, nj - 1);
            cell.z0 = Math.Max(Math.Min(MathUtil.ToIntSaturating(gz), nk - 2), 0); cell.z1 = Math.Min(cell.z0 + 1, nk - 1);

            // convert double coords to [0,1] range
            cell.fAx = gx - (double)cell.x0;
            cell.fAy = gy - (double)cell.y0;
            cell.fAz = gz - (double)cell.z0;
            return true;
        }


        /// <summary>
        /// False if the coordinate p is outside the samples of one axis; a point on the max face whose grid coordinate
        /// rounds past the last sample is moved onto it.
        /// </summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static bool OnAxis(ref double gridCoord, double p, double origin, double cellSize, int n)
        {
            if (gridCoord < 0 || n <= 0)
                return false;
            if (gridCoord > n - 1) {
                if (p > origin + cellSize * (n - 1))
                    return false;
                gridCoord = n - 1;
            }
            return true;
        }


        /// <summary> The interpolant from the corner values, fVxyz with 1 for the upper corner on that axis </summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public double Value(double fV000, double fV100, double fV001, double fV101, double fV010, double fV110, double fV011, double fV111)
        {
            // [TODO] it is possible to implement lerps here as a+(b-a)*t, saving a multiply and a variable.
            //   This is numerically worse, but since the grid values are floats and
            //   we are computing in doubles, does it matter?
            double OneMinusfAx = 1.0 - fAx;
            double sum = (OneMinusfAx * fV000 + fAx * fV100) * ((1 - fAy) * (1 - fAz));
            sum += (OneMinusfAx * fV001 + fAx * fV101) * ((1 - fAy) * (fAz));
            sum += (OneMinusfAx * fV010 + fAx * fV110) * ((fAy) * (1 - fAz));
            sum += (OneMinusfAx * fV011 + fAx * fV111) * ((fAy) * (fAz));
            return sum;
        }


        /// <summary> The gradient of the interpolant from the corner values, in world units </summary>
        public Vector3d Gradient(double fV000, double fV100, double fV001, double fV101, double fV010, double fV110, double fV011, double fV111, double cellSize)
        {
            // [TODO] can re-order this to vastly reduce number of ops!
            double gradX =
                -fV000 * (1 - fAy) * (1 - fAz) +
                -fV001 * (1 - fAy) * (fAz) +
                -fV010 * (fAy) * (1 - fAz) +
                -fV011 * (fAy) * (fAz) +
                 fV100 * (1 - fAy) * (1 - fAz) +
                 fV101 * (1 - fAy) * (fAz) +
                 fV110 * (fAy) * (1 - fAz) +
                 fV111 * (fAy) * (fAz);

            double gradY =
                -fV000 * (1 - fAx) * (1 - fAz) +
                -fV001 * (1 - fAx) * (fAz) +
                 fV010 * (1 - fAx) * (1 - fAz) +
                 fV011 * (1 - fAx) * (fAz) +
                -fV100 * (fAx) * (1 - fAz) +
                -fV101 * (fAx) * (fAz) +
                 fV110 * (fAx) * (1 - fAz) +
                 fV111 * (fAx) * (fAz);

            double gradZ =
                -fV000 * (1 - fAx) * (1 - fAy) +
                 fV001 * (1 - fAx) * (1 - fAy) +
                -fV010 * (1 - fAx) * (fAy) +
                 fV011 * (1 - fAx) * (fAy) +
                -fV100 * (fAx) * (1 - fAy) +
                 fV101 * (fAx) * (1 - fAy) +
                -fV110 * (fAx) * (fAy) +
                 fV111 * (fAx) * (fAy);

            // gradient above is per grid cell, convert to world units
            return new Vector3d(gradX, gradY, gradZ) / cellSize;
        }
    }
}
