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
            Vector3d gridPt = new Vector3d(
                ((pt.x - GridOrigin.x) / CellSize),
                ((pt.y - GridOrigin.y) / CellSize),
                ((pt.z - GridOrigin.z) / CellSize));

            // compute integer coordinates (floor, so points just below the origin are outside)
            int x0 = MathUtil.FloorToIntSaturating(gridPt.x);
            int y0 = MathUtil.FloorToIntSaturating(gridPt.y), y1 = y0 + 1;
            int z0 = MathUtil.FloorToIntSaturating(gridPt.z), z1 = z0 + 1;

            // clamp to grid (compared without x0 + 1: a saturated int.MaxValue, from a huge coordinate, must not wrap around, #804)
            // (the max faces are inside; there the last cell is used, an axis with one sample has one plane)
            if (!DenseGridTrilinearImplicit.OnAxis(ref gridPt.x, pt.x, GridOrigin.x, CellSize, Grid.ni) ||
                !DenseGridTrilinearImplicit.OnAxis(ref gridPt.y, pt.y, GridOrigin.y, CellSize, Grid.nj) ||
                !DenseGridTrilinearImplicit.OnAxis(ref gridPt.z, pt.z, GridOrigin.z, CellSize, Grid.nk))
                return Outside;
            x0 = Math.Max(Math.Min(x0, Grid.ni - 2), 0);
            y0 = Math.Max(Math.Min(y0, Grid.nj - 2), 0); y1 = Math.Min(y0 + 1, Grid.nj - 1);
            z0 = Math.Max(Math.Min(z0, Grid.nk - 2), 0); z1 = Math.Min(z0 + 1, Grid.nk - 1);

            // convert double coords to [0,1] range
            double fAx = gridPt.x - (double)x0;
            double fAy = gridPt.y - (double)y0;
            double fAz = gridPt.z - (double)z0;
            double OneMinusfAx = 1.0 - fAx;

            // compute trilinear interpolant. The code below tries to do this with the fewest 
            // number of variables, in hopes that optimizer will be clever about re-using registers, etc.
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
