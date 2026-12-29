// Copyright (c) Ryan Schmidt (rms@gradientspace.com) - All Rights Reserved
// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;


namespace g3
{

    /// <summary>
    /// [RMS] variant of DenseGridTrilinearImplicit that does lazy evaluation
    /// of Grid values.
    /// 
    /// Tri-linear interpolant for a 3D dense grid. Supports grid translation
    /// via GridOrigin, but does not support scaling or rotation. If you need those,
    /// you can wrap this in something that does the xform.
    /// </summary>
	public class CachingDenseGridTrilinearImplicit : BoundedImplicitFunction3d
    {
        public DenseGrid3f Grid;
        public double CellSize;
        public Vector3d GridOrigin;

        public ImplicitFunction3d AnalyticF;

        // value to return if query point is outside grid (in an SDF
        // outside is usually positive). Need to do math with this value,
        // so don't use double.MaxValue or square will overflow
        public double Outside = Math.Sqrt(Math.Sqrt(double.MaxValue));

        public float Invalid = float.MaxValue;

        public CachingDenseGridTrilinearImplicit(Vector3d gridOrigin, double cellSize, Vector3i gridDimensions)
        {
            Grid = new DenseGrid3f(gridDimensions.x, gridDimensions.y, gridDimensions.z, Invalid);
            GridOrigin = gridOrigin;
            CellSize = cellSize;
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
            float fa, fb;
            int i1 = Math.Min(i + 1, Grid.ni - 1);      // one sample on the x axis: the pair is that sample twice
            fa = Grid[i, j, k];
            fb = Grid[i1, j, k];

            if (fa == Invalid) {
                Vector3d p = grid_position(i, j, k);
                a = AnalyticF.Value(ref p);
                Grid[i, j, k] = (float)a;
            } else
                a = fa;

            if (fb == Invalid) {
                Vector3d p = grid_position(i1, j, k);
                b = AnalyticF.Value(ref p);
                Grid[i1, j, k] = (float)b;
            } else
                b = fb;
        }


        Vector3d grid_position(int i, int j, int k) {
            return new Vector3d( GridOrigin.x + CellSize * i, GridOrigin.y + CellSize * j, GridOrigin.z + CellSize*k );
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
