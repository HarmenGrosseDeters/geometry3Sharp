using System;
using System.Collections.Generic;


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


        /// <summary>
        /// False if the coordinate p is outside the samples of one axis; a point on the max face of
        /// <see cref="Bounds"/> whose grid coordinate rounds past the last sample is moved onto it.
        /// </summary>
        internal static bool OnAxis(ref double gridCoord, double p, double origin, double cellSize, int n)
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
            Vector3d gridPt = new Vector3d(
                ((pt.x - GridOrigin.x) / CellSize),
                ((pt.y - GridOrigin.y) / CellSize),
                ((pt.z - GridOrigin.z) / CellSize));

            // outside the sampled region (the max faces are inside; points just below the origin are not,
            // which truncation to int would round up to cell 0)
            if (!DenseGridTrilinearImplicit.OnAxis(ref gridPt.x, pt.x, GridOrigin.x, CellSize, Grid.ni) ||
                !DenseGridTrilinearImplicit.OnAxis(ref gridPt.y, pt.y, GridOrigin.y, CellSize, Grid.nj) ||
                !DenseGridTrilinearImplicit.OnAxis(ref gridPt.z, pt.z, GridOrigin.z, CellSize, Grid.nk))
                return Outside;

            // compute integer coordinates; on a max face use the last cell, an axis with one sample has one plane
            int x0 = Math.Max(Math.Min(MathUtil.ToIntSaturating(gridPt.x), Grid.ni - 2), 0);
            int y0 = Math.Max(Math.Min(MathUtil.ToIntSaturating(gridPt.y), Grid.nj - 2), 0), y1 = Math.Min(y0 + 1, Grid.nj - 1);
            int z0 = Math.Max(Math.Min(MathUtil.ToIntSaturating(gridPt.z), Grid.nk - 2), 0), z1 = Math.Min(z0 + 1, Grid.nk - 1);

            // convert double coords to [0,1] range
            double fAx = gridPt.x - (double)x0;
            double fAy = gridPt.y - (double)y0;
            double fAz = gridPt.z - (double)z0;
            double OneMinusfAx = 1.0 - fAx;

            // compute trilinear interpolant. The code below tries to do this with the fewest 
            // number of variables, in hopes that optimizer will be clever about re-using registgers, etc.
            // Commented code at bottom is fully-expanded version.
            // [TODO] it is possible to implement lerps here as a+(b-a)*t, saving a multiply and a variable.
            //   This is numerically worse, but since the grid values are floats and
            //   we are computing in doubles, does it matter?
            double xa, xb;

            get_value_pair(x0, y0, z0, out xa, out xb);
            double yz = (1 - fAy) * (1 - fAz);
            double sum = (OneMinusfAx * xa + fAx * xb) * yz;

            get_value_pair(x0, y0, z1, out xa, out xb);
            yz = (1 - fAy) * (fAz);
            sum += (OneMinusfAx * xa + fAx * xb) * yz;

            get_value_pair(x0, y1, z0, out xa, out xb);
            yz = (fAy) * (1 - fAz);
            sum += (OneMinusfAx * xa + fAx * xb) * yz;

            get_value_pair(x0, y1, z1, out xa, out xb);
            yz = (fAy) * (fAz);
            sum += (OneMinusfAx * xa + fAx * xb) * yz;

            return sum;

            // fV### is grid cell corner index
            //return
            //    fV000 * (1 - fAx) * (1 - fAy) * (1 - fAz) +
            //    fV001 * (1 - fAx) * (1 - fAy) * (fAz) +
            //    fV010 * (1 - fAx) * (fAy) * (1 - fAz) +
            //    fV011 * (1 - fAx) * (fAy) * (fAz) +
            //    fV100 * (fAx) * (1 - fAy) * (1 - fAz) +
            //    fV101 * (fAx) * (1 - fAy) * (fAz) +
            //    fV110 * (fAx) * (fAy) * (1 - fAz) +
            //    fV111 * (fAx) * (fAy) * (fAz);
        }



        void get_value_pair(int i, int j, int k, out double a, out double b)
        {
            if (Grid.ni > 1)
                Grid.get_x_pair(i, j, k, out a, out b);
            else
                a = b = Grid[i, j, k];
        }


        public Vector3d Gradient(ref Vector3d pt)
        {
            Vector3d gridPt = new Vector3d(
                ((pt.x - GridOrigin.x) / CellSize),
                ((pt.y - GridOrigin.y) / CellSize),
                ((pt.z - GridOrigin.z) / CellSize));

            // zero outside the sampled region; on a max face the derivative of the last cell (as in Value)
            if (!DenseGridTrilinearImplicit.OnAxis(ref gridPt.x, pt.x, GridOrigin.x, CellSize, Grid.ni) ||
                !DenseGridTrilinearImplicit.OnAxis(ref gridPt.y, pt.y, GridOrigin.y, CellSize, Grid.nj) ||
                !DenseGridTrilinearImplicit.OnAxis(ref gridPt.z, pt.z, GridOrigin.z, CellSize, Grid.nk))
                return Vector3d.Zero;

            // compute integer coordinates
            int x0 = Math.Max(Math.Min(MathUtil.ToIntSaturating(gridPt.x), Grid.ni - 2), 0);
            int y0 = Math.Max(Math.Min(MathUtil.ToIntSaturating(gridPt.y), Grid.nj - 2), 0), y1 = Math.Min(y0 + 1, Grid.nj - 1);
            int z0 = Math.Max(Math.Min(MathUtil.ToIntSaturating(gridPt.z), Grid.nk - 2), 0), z1 = Math.Min(z0 + 1, Grid.nk - 1);

            // convert double coords to [0,1] range
            double fAx = gridPt.x - (double)x0;
            double fAy = gridPt.y - (double)y0;
            double fAz = gridPt.z - (double)z0;

            double fV000, fV100;
            get_value_pair(x0, y0, z0, out fV000, out fV100);
            double fV010, fV110;
            get_value_pair(x0, y1, z0, out fV010, out fV110);
            double fV001, fV101;
            get_value_pair(x0, y0, z1, out fV001, out fV101);
            double fV011, fV111;
            get_value_pair(x0, y1, z1, out fV011, out fV111);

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
            return new Vector3d(gradX, gradY, gradZ) / CellSize;
        }

    }

}
