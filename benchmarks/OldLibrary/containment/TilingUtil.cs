using System;
using System.Collections.Generic;

namespace g3
{
	public static class TilingUtil
	{


		/// <summary>
		/// Regular-grid tiling of element inside bounds, with spacing between elements
		/// Returns list of translations to element.
		/// Always allows at least one row and column, even if element overflows bounds in that dimension.
		/// </summary>
		public static List<Vector2d> BoundedRegularTiling2(AxisAlignedBox2d element, AxisAlignedBox2d bounds,
														   double spacing)
		{
			Vector2d oshift = -element.Min;
			double w = element.Width; double h = element.Height;

			int nx = Math.Max(1, MathUtil.ToIntSaturating(bounds.Width / w));
			double spacew = (nx - 1) * spacing;
			while (nx > 1 && bounds.Width - (w * nx + spacew) < 0) {
				nx--;
				spacew = (nx - 1) * spacing;
			}

			int ny = Math.Max(1, MathUtil.ToIntSaturating(bounds.Height / h));
			double spaceh = (ny - 1) * spacing;
			while (ny > 1 && bounds.Height - (h * ny + spaceh) < 0) {
				ny--;
				spaceh = (ny - 1) * spacing;
			}

			List<Vector2d> translations = new List<Vector2d>();
			for (int yi = 0; yi < ny; ++yi) {
				double dy = yi * h + yi * spacing;
				for (int xi = 0; xi < nx; ++xi) {
					double dx = xi * w + xi * spacing;
					translations.Add(new Vector2d(dx, dy) + oshift + bounds.Min);
				}
			}

			return translations;
		}





		/// <summary>
		/// hex-grid tiling of circles inside bounds, with at least spacing between any two circles
		/// Returns list of translations to element.
		/// Always allows at least one row and column, even if element overflows bounds in that dimension.
		/// The element box must be square. This is checked with an absolute tolerance (MathUtil.Epsilonf), so boxes
		/// with sides below about 1e-7 pass whatever their shape; the width is then the diameter.
		/// </summary>
		public static List<Vector2d> BoundedCircleTiling2(AxisAlignedBox2d element, AxisAlignedBox2d bounds,
													   	  double spacing)
		{
			Vector2d oshift = -element.Min;
			double w = element.Width; double h = element.Height;
			if (MathUtil.EpsilonEqual(w, h, MathUtil.Epsilonf) == false)
				throw new Exception("BoundedHexTiling2: input box is not square");

			// neighbors in a row, and in the next row, are one pitch apart
			double pitch = w + spacing;
			if (!(pitch > 0))
				throw new ArgumentOutOfRangeException(nameof(spacing), "BoundedCircleTiling2: spacing must be larger than minus the diameter");
			double rowStep = pitch * MathUtil.SqrtThree / 2;
			double shift = pitch / 2;

			// how many circles, one step apart, fit into the length (a circle that just fits counts)
			int fit(double length, double step)
			{
				double n = (length - w) / step + 1e-9;
				return n < 0 ? 0 : MathUtil.ToIntSaturating(Math.Floor(n)) + 1;
			}

			int ny = Math.Max(1, fit(bounds.Height, rowStep));
			// even rows start at x=0, odd rows half a pitch further right, so they may hold one circle less
			int nx_even = Math.Max(1, fit(bounds.Width, pitch));
			int nx_odd = Math.Min(nx_even, fit(bounds.Width - shift, pitch));

			List<Vector2d> translations = new List<Vector2d>();
			for (int yi = 0; yi < ny; ++yi) {
				double dy = yi * rowStep;

				// x shift and count are different on odd rows
				double shiftx = shift;
				int nx = nx_odd;
				if (yi % 2 == 0) {
					shiftx = 0;
					nx = nx_even;
				}

				for (int xi = 0; xi < nx; ++xi) {
					double dx = shiftx + xi * pitch;
					translations.Add(new Vector2d(dx, dy) + oshift + bounds.Min);
				}
			}

			return translations;
		}

	}
}
