using System;
using System.Collections.Generic;

namespace g3
{
	// ported from WildMagic5 Wm5ApprQuadraticFit2
	public static class QuadraticFit2
	{
		// The quadratic fit is
		//
		//   0 = C[0] + C[1]*X + C[2]*Y + C[3]*X^2 + C[4]*Y^2 + C[5]*X*Y
		//
		// subject to Length(C) = 1.  Minimize E(C) = C^t M C with Length(C) = 1
		// and M = (sum_i V_i)(sum_i V_i)^t where
		//
		//   V = (1, X, Y, X^2, Y^2, X*Y)
		//         
		// The minimum value is the smallest eigenvalue of M and C is a corresponding
		// unit length eigenvector.
		//
		// Input:
		//   n = number of points to fit
		//   p[0..n-1] = array of points to fit
		//
		// Output:
		//   c[0..5] = coefficients of quadratic fit (the eigenvector)
		//   return value of function is nonnegative and a measure of the fit
		//   (the minimum eigenvalue; 0 = exact fit, positive otherwise)

		// Canonical forms.  The quadratic equation can be factored into
		// P^T A P + B^T P + K = 0 where P = (X,Y,Z), K = C[0], B = (C[1],C[2],C[3]),
		// and A is a 3x3 symmetric matrix with A00 = C[4], A11 = C[5], A22 = C[6],
		// A01 = C[7]/2, A02 = C[8]/2, and A12 = C[9]/2.  Matrix A = R^T D R where
		// R is orthogonal and D is diagonal (using an eigendecomposition).  Define
		// V = R P = (v0,v1,v2), E = R B = (e0,e1,e2), D = diag(d0,d1,d2), and f = K
		// to obtain
		//
		//   d0 v0^2 + d1 v1^2 + d2 v^2 + e0 v0 + e1 v1 + e2 v2 + f = 0
		//
		// The characterization depends on the signs of the d_i.
		public static double Fit(Vector2d[] points, double[] coefficients) {
			DenseMatrix A = new DenseMatrix(6, 6);
			int numPoints = points.Length;
			for (int i = 0; i < numPoints; ++i) {
				double x = points[i].x;
				double y = points[i].y;
				double x2 = x * x;
				double y2 = y * y;
				double xy = x * y;
				double x3 = x * x2;
				double xy2 = x * y2;
				double x2y = x * xy;
				double y3 = y * y2;
				double x4 = x * x3;
				double x2y2 = x * xy2;
				double x3y = x * x2y;
				double y4 = y * y3;
				double xy3 = x * y3;

				A[0, 1] += x;
				A[0, 2] += y;
				A[0, 3] += x2;
				A[0, 4] += y2;
				A[0, 5] += xy;
				A[1, 3] += x3;
				A[1, 4] += xy2;
				A[1, 5] += x2y;
				A[2, 4] += y3;
				A[3, 3] += x4;
				A[3, 4] += x2y2;
				A[3, 5] += x3y;
				A[4, 4] += y4;
				A[4, 5] += xy3;
			}

			A[0, 0] = (double)numPoints;
			A[1, 1] = A[0, 3];
			A[1, 2] = A[0, 5];
			A[2, 2] = A[0, 4];
			A[2, 3] = A[1, 5];
			A[2, 5] = A[1, 4];
			A[5, 5] = A[3, 4];

			for (int row = 0; row < 6; ++row) {
				for (int col = 0; col < row; ++col) {
					A[row, col] = A[col, row];
				}
			}

			double invNumPoints = 1.0 / (double)numPoints;
			for (int row = 0; row < 6; ++row) {
				for (int col = 0; col < 6; ++col) {
					A[row, col] *= invNumPoints;
				}
			}

			SymmetricEigenSolver es = new SymmetricEigenSolver(6, 1024);
			es.Solve(A.Buffer, SymmetricEigenSolver.SortType.Increasing);
			es.GetEigenvector(0, coefficients);

			// For an exact fit, numeric round-off errors might make the minimum
			// eigenvalue just slightly negative.  Return the absolute value since
			// the application might rely on the return value being nonnegative.
			return Math.Abs(es.GetEigenvalue(0));
		}



		// If you think your points are nearly circular, use this.  The circle is of
		// the form C'[0]+C'[1]*X+C'[2]*Y+C'[3]*(X^2+Y^2), where Length(C') = 1.  The
		// function returns C = (C'[0]/C'[3],C'[1]/C'[3],C'[2]/C'[3]), so the fitted
		// circle is C[0]+C[1]*X+C[2]*Y+X^2+Y^2.  The center is (xc,yc) =
		// -0.5*(C[1],C[2]) and the radius is r = sqrt(xc*xc+yc*yc-C[0]).
		// Outside the well-conditioned box (max|coord| < 2^16, ext > 2^-16,
		// max|coord| <= 1024*ext), points are centred and normalized by a power of two first.
		/// <summary>
		/// Fit a 2D circle to <paramref name="points"/> in the algebraic least-squares sense, returning the nonnegative
		/// smallest eigenvalue (0 for an exact fit). Ordinary well-conditioned inputs (<c>max|coord| &lt; 2^16</c>,
		/// <c>ext &gt; 2^-16</c>, and <c>max|coord| &lt;= 1024 * ext</c>) use the raw-coordinate upstream path; inputs
		/// outside that range (e.g., UTM coordinates or extreme scales) are centred and power-of-two normalized first.
		/// On failure (e.g., empty, non-finite, collinear, or degenerate points producing a non-finite center or
		/// radius), sets <paramref name="circle"/> to <c>new Circle2d(Vector2d.Zero, 0)</c> and returns
		/// <see cref="double.MaxValue"/>.
		/// </summary>
		public static double FitCircle2(Vector2d[] points, out Circle2d circle )
		{
			int numPoints = points.Length;
			if (numPoints == 0) {
				circle = new Circle2d(Vector2d.Zero, 0);
				return double.MaxValue;
			}

			double minX = points[0].x, maxX = minX;
			double minY = points[0].y, maxY = minY;
			double maxAbsX = 0.0, maxAbsY = 0.0;
			for (int i = 0; i < numPoints; ++i) {
				Vector2d p = points[i];
				if (!p.IsFinite) {
					circle = new Circle2d(Vector2d.Zero, 0);
					return double.MaxValue;
				}
				if (p.x < minX) minX = p.x;
				if (p.x > maxX) maxX = p.x;
				if (p.y < minY) minY = p.y;
				if (p.y > maxY) maxY = p.y;
				double ax = Math.Abs(p.x);
				double ay = Math.Abs(p.y);
				if (ax > maxAbsX) maxAbsX = ax;
				if (ay > maxAbsY) maxAbsY = ay;
			}

			double maxCoord = Math.Max(maxAbsX, maxAbsY);
			double ext = Math.Max(maxX - minX, maxY - minY);
			const double LegacyMaxCoord = 65536.0;         // 2^16
			const double LegacyMinExt = 1.0 / 65536.0;     // 2^-16
			if (maxCoord < LegacyMaxCoord && ext > LegacyMinExt && maxCoord <= 1024.0 * ext) {
				return FitCircle2Legacy(points, out circle);
			}

			// Centre at the centroid using per-axis power-of-two exponents and shifts relative to points[0],
			// avoiding overflow near double.MaxValue, offset cancellation at UTM coordinates (R37), and
			// underflow on mixed-exponent collinear points while keeping 2^k scaling bit-exact on this path.
			int coordExpX = (maxAbsX > 0.0) ? MathUtil.FloorLog2(maxAbsX) : 0;
			int coordExpY = (maxAbsY > 0.0) ? MathUtil.FloorLog2(maxAbsY) : 0;
			Vector2d p0 = points[0];
			double q0x = ExactPoint3.ScaleB(p0.x, -coordExpX);
			double q0y = ExactPoint3.ScaleB(p0.y, -coordExpY);
			double sumDx = 0.0, sumDy = 0.0;
			for (int i = 1; i < numPoints; ++i) {
				sumDx += ExactPoint3.ScaleB(points[i].x, -coordExpX) - q0x;
				sumDy += ExactPoint3.ScaleB(points[i].y, -coordExpY) - q0y;
			}
			double invNumPoints = 1.0 / (double)numPoints;
			double meanDx = sumDx * invNumPoints;
			double meanDy = sumDy * invNumPoints;

			double maxUx = 0.0, maxUy = 0.0;
			for (int i = 0; i < numPoints; ++i) {
				double ax = Math.Abs((ExactPoint3.ScaleB(points[i].x, -coordExpX) - q0x) - meanDx);
				double ay = Math.Abs((ExactPoint3.ScaleB(points[i].y, -coordExpY) - q0y) - meanDy);
				if (ax > maxUx) maxUx = ax;
				if (ay > maxUy) maxUy = ay;
			}

			if (maxUx == 0.0 && maxUy == 0.0) {
				circle = new Circle2d(p0, 0);
				return 0.0;
			}

			int expX = (maxUx > 0.0) ? (coordExpX + MathUtil.FloorLog2(maxUx)) : int.MinValue;
			int expY = (maxUy > 0.0) ? (coordExpY + MathUtil.FloorLog2(maxUy)) : int.MinValue;
			int scaleExp = Math.Max(expX, expY);
			int normShiftX = coordExpX - scaleExp;
			int normShiftY = coordExpY - scaleExp;

			DenseMatrix A = new DenseMatrix(4, 4);
			for (int i = 0; i < numPoints; ++i) {
				double ux = (ExactPoint3.ScaleB(points[i].x, -coordExpX) - q0x) - meanDx;
				double uy = (ExactPoint3.ScaleB(points[i].y, -coordExpY) - q0y) - meanDy;
				double x = ExactPoint3.ScaleB(ux, normShiftX);
				double y = ExactPoint3.ScaleB(uy, normShiftY);
				double x2 = x * x;
				double y2 = y * y;
				double xy = x * y;
				double r2 = x2 + y2;
				double xr2 = x * r2;
				double yr2 = y * r2;
				double r4 = r2 * r2;

				A[0, 1] += x;
				A[0, 2] += y;
				A[0, 3] += r2;
				A[1, 1] += x2;
				A[1, 2] += xy;
				A[1, 3] += xr2;
				A[2, 2] += y2;
				A[2, 3] += yr2;
				A[3, 3] += r4;
			}

			A[0, 0] = (double)numPoints;

			for (int row = 0; row < 4; ++row) {
				for (int col = 0; col < row; ++col) {
					A[row, col] = A[col, row];
				}
			}

			for (int row = 0; row < 4; ++row) {
				for (int col = 0; col < 4; ++col) {
					A[row, col] *= invNumPoints;
				}
			}

			SymmetricEigenSolver es = new SymmetricEigenSolver(4, 1024);
			es.Solve(A.Buffer, SymmetricEigenSolver.SortType.Increasing);
			double[] evector = new double[4];
			es.GetEigenvector(0, evector);

			double inv = 1.0 / evector[3];
			Vector3d coefficients = Vector3d.Zero;
			for (int row = 0; row < 3; ++row) {
				coefficients[row] = inv * evector[row];
			}

			Vector2d localCenter = new Vector2d(-0.5 * coefficients[1], -0.5 * coefficients[2]);
			// In the centred frame mean(x) = mean(y) = 0 and A[0,0] = 1 with mean(r^2) > 0, so by
			// Rayleigh-Ritz lambda_min < 1 and row 0 gives C[0] = -mean(r^2)/(1 - lambda_min) < 0;
			// hence localCenter.LengthSquared - C[0] > 0 (if rounding ever yields < 0, Sqrt -> NaN -> failure).
			double localR = Math.Sqrt(localCenter.LengthSquared - coefficients[0]);
			double cx = (normShiftX >= 0)
				? ExactPoint3.ScaleB(q0x + (meanDx + ExactPoint3.ScaleB(localCenter.x, -normShiftX)), coordExpX)
				: ExactPoint3.ScaleB(ExactPoint3.ScaleB(q0x + meanDx, normShiftX) + localCenter.x, scaleExp);
			double cy = (normShiftY >= 0)
				? ExactPoint3.ScaleB(q0y + (meanDy + ExactPoint3.ScaleB(localCenter.y, -normShiftY)), coordExpY)
				: ExactPoint3.ScaleB(ExactPoint3.ScaleB(q0y + meanDy, normShiftY) + localCenter.y, scaleExp);
			Vector2d center = new Vector2d(cx, cy);
			double r = ExactPoint3.ScaleB(localR, scaleExp);
			if (!center.IsFinite || !MathUtil.IsFinite(r)) {
				circle = new Circle2d(Vector2d.Zero, 0);
				return double.MaxValue;
			}
			circle = new Circle2d(center, r);

			// For an exact fit, numeric round-off errors might make the minimum
			// eigenvalue just slightly negative.  Return the absolute value since
			// the application might rely on the return value being nonnegative.
			return Math.Abs(es.GetEigenvalue(0));
		}

		static double FitCircle2Legacy(Vector2d[] points, out Circle2d circle)
		{
			DenseMatrix A = new DenseMatrix(4, 4);
			int numPoints = points.Length;
			for (int i = 0; i < numPoints; ++i) {
				double x = points[i].x;
				double y = points[i].y;
				double x2 = x * x;
				double y2 = y * y;
				double xy = x * y;
				double r2 = x2 + y2;
				double xr2 = x * r2;
				double yr2 = y * r2;
				double r4 = r2 * r2;

				A[0, 1] += x;
				A[0, 2] += y;
				A[0, 3] += r2;
				A[1, 1] += x2;
				A[1, 2] += xy;
				A[1, 3] += xr2;
				A[2, 2] += y2;
				A[2, 3] += yr2;
				A[3, 3] += r4;
			}

			A[0, 0] = (double)numPoints;

			for (int row = 0; row < 4; ++row) {
				for (int col = 0; col < row; ++col) {
					A[row, col] = A[col, row];
				}
			}

			double invNumPoints = 1.0 / (double)numPoints;
			for (int row = 0; row < 4; ++row) {
				for (int col = 0; col < 4; ++col) {
					A[row, col] *= invNumPoints;
				}
			}

			SymmetricEigenSolver es = new SymmetricEigenSolver(4, 1024);
			es.Solve(A.Buffer, SymmetricEigenSolver.SortType.Increasing);
			double[] evector = new double[4];
			es.GetEigenvector(0, evector);

			double inv = 1.0 / evector[3];
			Vector3d coefficients = Vector3d.Zero;
			for (int row = 0; row < 3; ++row) {
				coefficients[row] = inv * evector[row];
			}

			Vector2d center = new Vector2d(-0.5 * coefficients[1], -0.5 * coefficients[2]);
			double r = Math.Sqrt(Math.Abs(center.LengthSquared - coefficients[0]));
			if (!center.IsFinite || !MathUtil.IsFinite(r)) {
				circle = new Circle2d(Vector2d.Zero, 0);
				return double.MaxValue;
			}
			circle = new Circle2d(center, r);

			return Math.Abs(es.GetEigenvalue(0));
		}

	}
}
