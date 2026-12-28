using System;
using System.Collections.Generic;
using System.Runtime.CompilerServices;


namespace g3
{

    /// <summary>
    /// Tri-linear interpolant for a 3D dense grid. Supports grid translation
    /// via GridOrigin, but does not support scaling or rotation. If you need those,
    /// you can wrap this in something that does the xform.
    /// The samples span [GridOrigin, GridOrigin + CellSize * (n - 1)] on each axis, faces included; an axis with one
    /// sample is a plane of that width zero. An empty grid has empty bounds and every point is outside.
    /// </summary>
	public class DenseGridTrilinearImplicit : BoundedImplicitFunction3d
    {
        public DenseGrid3f Grid;
        public double CellSize;
        public Vector3d GridOrigin;

        // value to return if query point is outside grid (in an SDF
        // outside is usually positive). Need to do math with this value,
        // so don't use double.MaxValue or square will overflow
        public double Outside = Math.Sqrt(Math.Sqrt(double.MaxValue));

        public DenseGridTrilinearImplicit(DenseGrid3f grid, Vector3d gridOrigin, double cellSize)
        {
            Grid = grid;
            GridOrigin = gridOrigin;
            CellSize = cellSize;
        }
        public DenseGridTrilinearImplicit(MeshSignedDistanceGrid sdf_grid)
        {
            Grid = sdf_grid.Grid;
            GridOrigin = sdf_grid.GridOriginD;
            CellSize = sdf_grid.CellSize;
        }


        public AxisAlignedBox3d Bounds()
		{
			if (Grid.ni <= 0 || Grid.nj <= 0 || Grid.nk <= 0)
				return AxisAlignedBox3d.Empty;
			return new AxisAlignedBox3d(
				GridOrigin.x, GridOrigin.y, GridOrigin.z,
				GridOrigin.x + CellSize * (Grid.ni - 1),
				GridOrigin.y + CellSize * (Grid.nj - 1),
				GridOrigin.z + CellSize * (Grid.nk - 1));
		}


        public double Value(ref Vector3d pt)
        {
            if (!TrilinearCell.Find(pt, GridOrigin, CellSize, Grid.ni, Grid.nj, Grid.nk, out TrilinearCell c))
                return Outside;
            get_value_pair(c.x0, c.y0, c.z0, out double fV000, out double fV100);
            get_value_pair(c.x0, c.y0, c.z1, out double fV001, out double fV101);
            get_value_pair(c.x0, c.y1, c.z0, out double fV010, out double fV110);
            get_value_pair(c.x0, c.y1, c.z1, out double fV011, out double fV111);
            return c.Value(fV000, fV100, fV001, fV101, fV010, fV110, fV011, fV111);
        }


        void get_value_pair(int i, int j, int k, out double a, out double b)
        {
            if (Grid.ni > 1)
                Grid.get_x_pair(i, j, k, out a, out b);
            else
                a = b = Grid[i, j, k];
        }


        /// <summary> Gradient of the interpolant; zero outside the sampled region, on a max face the derivative of the last cell (as in Value) </summary>
        public Vector3d Gradient(ref Vector3d pt)
        {
            if (!TrilinearCell.Find(pt, GridOrigin, CellSize, Grid.ni, Grid.nj, Grid.nk, out TrilinearCell c))
                return Vector3d.Zero;
            get_value_pair(c.x0, c.y0, c.z0, out double fV000, out double fV100);
            get_value_pair(c.x0, c.y1, c.z0, out double fV010, out double fV110);
            get_value_pair(c.x0, c.y0, c.z1, out double fV001, out double fV101);
            get_value_pair(c.x0, c.y1, c.z1, out double fV011, out double fV111);
            return c.Gradient(fV000, fV100, fV001, fV101, fV010, fV110, fV011, fV111, CellSize);
        }

    }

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
