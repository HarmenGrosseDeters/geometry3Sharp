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

}
