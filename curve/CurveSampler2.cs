using System;
using System.Collections.Generic;

namespace g3 {
	
	public static class CurveSampler2 
	{
		/// <summary>
		/// Samples of the curve: about fSpacingLength apart along a curve with arc length, else fSpacingT in its parameter. An open curve
		/// gets its two ends. A closed curve does not repeat its first point, and gets at least three points at any spacing. The spacing
		/// has to be finer than the details of the curve: the polygon of a coarse sampling can cut off or even turn over a concave part.
		/// </summary>
		public static VectorArray2d AutoSample(IParametricCurve2d curve, double fSpacingLength, double fSpacingT)
		{
			return AutoSample(curve, fSpacingLength, fSpacingT, MinSamples(curve));
		}

		static VectorArray2d AutoSample(IParametricCurve2d curve, double fSpacingLength, double fSpacingT, int nMin)
		{
			if ( curve is ParametricCurveSequence2 )
				return AutoSample(curve as ParametricCurveSequence2, fSpacingLength, fSpacingT, nMin);

			if ( curve.HasArcLength ) {
				if ( curve is NURBSCurve2 )
					return SampleNURBSHybrid(curve as NURBSCurve2, fSpacingLength, nMin);
				else
					return SampleArcLen(curve, fSpacingLength, nMin);
			} else {
				return SampleT(curve, fSpacingT, nMin);
			}
		}

		// two points are the ends of an open curve, but a closed one has no area below three
		static int MinSamples(IParametricCurve2d curve)
		{
			return curve.IsClosed ? 3 : 2;
		}



		/// <summary>
		/// N samples of the curve with equal steps of its parameter. An open curve gets its two ends, a closed one does not repeat its
		/// first point. One sample is the start.
		/// </summary>
		public static VectorArray2d SampleT(IParametricCurve2d curve, int N)
		{
            double fLenT = curve.ParamLength;
			VectorArray2d vec = new VectorArray2d(N);
            double divide = (curve.IsClosed) ? (double)N : (double)Math.Max(N - 1, 1);
			for ( int i = 0; i < N; ++i ) {
				double t = (double)i / divide;
				vec[i] = curve.SampleT(t * fLenT);
			}
			return vec;
		}


		/// <summary>
		/// N samples of the curve from parameter t0 to t1, both included, with equal steps. One sample is that at t0.
		/// </summary>
		public static VectorArray2d SampleTRange(IParametricCurve2d curve, int N, double t0, double t1)
		{
			VectorArray2d vec = new VectorArray2d(N);
			for ( int i = 0; i < N; ++i ) {
				double alpha = (double)i / (double)Math.Max(N-1, 1);
                double t = (1 - alpha) * t0 + alpha * t1;
				vec[i] = curve.SampleT(t);
			}
			return vec;
		}


		public static VectorArray2d SampleT(IParametricCurve2d curve, double fSpacing)
		{
			return SampleT(curve, fSpacing, MinSamples(curve));
		}

		static VectorArray2d SampleT(IParametricCurve2d curve, double fSpacing, int nMin)
		{
            double fLenT = curve.ParamLength;

			int nSteps = Math.Max( MathUtil.ToIntSaturating(fLenT / fSpacing)+1, nMin );

			VectorArray2d vec = new VectorArray2d(nSteps);

            // a closed curve ends where it starts, so the last sample would repeat the first one
            double divide = (curve.IsClosed) ? (double)nSteps : (double)(nSteps - 1);
			for ( int i = 0; i < nSteps; ++i ) {
				double t = (double)i / divide;
				vec[i] = curve.SampleT(t * fLenT);
			}

			return vec;
		}


		public static VectorArray2d SampleArcLen(IParametricCurve2d curve, double fSpacing) 
		{
			return SampleArcLen(curve, fSpacing, MinSamples(curve));
		}

		static VectorArray2d SampleArcLen(IParametricCurve2d curve, double fSpacing, int nMin)
		{
			if ( curve.HasArcLength == false )
				throw new InvalidOperationException("CurveSampler2.SampleArcLen: curve does not support arc length sampling!");

			double fLen = curve.ArcLength;
            if ( ! (fLen > 0) ) {       // a point: arc length does not say where on the curve a sample is
                return SampleT(curve, curve.IsClosed ? nMin : 2);
            }
			int nSteps = Math.Max( MathUtil.ToIntSaturating(fLen / fSpacing)+1, nMin );

			VectorArray2d vec = new VectorArray2d(nSteps);

            // a closed curve ends where it starts, so the last sample would repeat the first one
            double divide = (curve.IsClosed) ? (double)nSteps : (double)(nSteps - 1);
			for ( int i = 0; i < nSteps; ++i ) {
				double t = (double)i / divide;
				vec[i] = curve.SampleArcLength(t * fLen);
			}

			return vec;
		}


		// special case nurbs sampler. Computes a separate sampling of each unique knot interval
		// of the curve parameter space. Reasoning:
		//   1) computing Arc Length of an entire nurbs curve is quite slow if the curve has
		//      repeated knots. these become discontinuities which mean the numerical integrator
		//      has to do a lot of work. Instead we integrate between the discontinuities.
		//   2) by sampling per-knot-interval, we ensure we always place a sample at each knot
		//      value. If we don't do this, we can "miss" the sharp corners at duplicate knots.
		//   3) within each interval, we compute arc length and # of steps, but then sample
		//      by subdividing the T-interval. This is not precise arc-length sampling but
		//      is closer than uniform-T along the curve. And it means we don't have to
		//      do an arc-length evaluation for each point, which is very expensive!!
		// Only the time interval of the curve is sampled. IsClosed is what the caller has set: for a part of a closed curve
		// it has to be false, or the last point is left out.
		public static VectorArray2d SampleNURBSHybrid(NURBSCurve2 curve, double fSpacing)
		{
			return SampleNURBSHybrid(curve, fSpacing, MinSamples(curve));
		}

		static VectorArray2d SampleNURBSHybrid(NURBSCurve2 curve, double fSpacing, int nMin)
		{
			List<double> intervals = GetParamIntervals(curve);
			int N = intervals.Count-1;
			int nMinSpan = (N == 1) ? nMin : 2;		// two spans have four samples

			VectorArray2d[] spans = new VectorArray2d[N];
			int nTotal = 0;

			for ( int i = 0; i < N; ++i ) {
				double t0 = intervals[i];
				double t1 = intervals[i+1];
				double fLen = curve.GetLength(t0,t1);

				int nSteps = Math.Max( MathUtil.ToIntSaturating(fLen / fSpacing)+1, nMinSpan );
				double div = 1.0 / nSteps;
				if ( curve.IsClosed == false && i == N-1 ) {
					nSteps++;
					div = 1.0 / (nSteps-1);
				} 

				VectorArray2d vec = new VectorArray2d(nSteps);
				for ( int j = 0; j < nSteps; ++j ) {
					double a = (double)j * div;
					double t = (1-a)*t0 + (a)*t1;
					vec[j] = curve.GetPosition(t);
				}
				spans[i] = vec;
				nTotal += nSteps;
			}

			VectorArray2d final = new VectorArray2d(nTotal);
			int iStart = 0;
			for ( int i = 0; i < N; ++i ) {
				final.Set(iStart, spans[i].Count, spans[i] );
				iStart += spans[i].Count;
			}

			return final;
		}



		// the unique knots inside the time interval of the curve (see SetTimeInterval), and its two ends. Outside of [0,1] a periodic
		// curve repeats its knots, and an open curve has nothing to sample. A knot that differs from the one before or from an end
		// only by rounding is left out (0.6 and 3 * 0.2)
		static List<double> GetParamIntervals(NURBSCurve2 curve)
		{
			double t0 = curve.GetMinTime(), t1 = curve.GetMaxTime();
			List<double> knots = curve.GetParamIntervals();
			double first = 0, last = 0;
			if ( curve.IsPeriodic ) {
				first = Math.Floor(t0);
				last = Math.Floor(t1);
				if ( first + 1 == first || last + 1 == last )
					throw new ArgumentException("CurveSampler2: the time interval of the curve is too far from 0");
			} else {
				t0 = MathUtil.Clamp(t0, 0.0, 1.0);
				t1 = MathUtil.Clamp(t1, 0.0, 1.0);
			}
			double tol = 4 * MathUtil.Epsilon * Math.Max(1, Math.Max(Math.Abs(t0), Math.Abs(t1)));
			List<double> intervals = new List<double>() { t0 };
			for ( double turn = first; turn <= last; ++turn ) {
				foreach ( double knot in knots ) {
					double t = turn + knot;
					if ( t > intervals[intervals.Count-1] + tol && t < t1 - tol )
						intervals.Add(t);
				}
			}
			intervals.Add(t1);
			return intervals;
		}



		public static VectorArray2d AutoSample(ParametricCurveSequence2 curves, double fSpacingLength, double fSpacingT)
		{
			return AutoSample(curves, fSpacingLength, fSpacingT, MinSamples(curves));
		}

		static VectorArray2d AutoSample(ParametricCurveSequence2 curves, double fSpacingLength, double fSpacingT, int nMin)
		{
			// If that gives too few points, or points of a closed curve that lie on a line (eg the ends of a half circle and of its
			// diameter), the parts get one or two samples between their ends. A curve that is flat itself keeps the first samples.
			VectorArray2d first = null;
			for ( int nMinPart = 2; nMinPart <= 4; ++nMinPart ) {
				VectorArray2d vec = SampleParts(curves, fSpacingLength, fSpacingT, nMinPart);
				if ( vec.Count >= nMin && (curves.IsClosed == false || IsFlat(vec) == false) )
					return vec;
				first = first ?? vec;
			}
			return first;
		}

		// true if the polygon has no area, up to the rounding of its coordinates
		static bool IsFlat(VectorArray2d polygon)
		{
			double fArea2 = 0, fSizeSqr = 0, fMaxAbs = 0;
			int N = polygon.Count;
			for ( int i = 0; i < N; ++i ) {
				Vector2d a = polygon[i] - polygon[0], b = polygon[(i+1) % N] - polygon[0];
				fArea2 += a.x * b.y - a.y * b.x;
				fSizeSqr = Math.Max(fSizeSqr, a.LengthSquared);
				fMaxAbs = Math.Max(fMaxAbs, Math.Max(Math.Abs(polygon[i].x), Math.Abs(polygon[i].y)));
			}
			return ! (Math.Abs(fArea2) > 64 * MathUtil.Epsilon * fMaxAbs * Math.Sqrt(fSizeSqr));
		}

		// true if the samples of the curve go back to their first point without repeating it: a closed curve, or an open sequence of only one
		static bool LacksEnd(IParametricCurve2d curve)
		{
			if ( curve.IsClosed || ! (curve is ParametricCurveSequence2) )
				return curve.IsClosed;
			List<IParametricCurve2d> parts = new List<IParametricCurve2d>();
			foreach ( IParametricCurve2d c in ((ParametricCurveSequence2)curve).Curves ) {
				if ( IsEmpty(c) == false )
					parts.Add(c);
			}
			return parts.Count == 1 && LacksEnd(parts[0]);
		}

		static bool IsEmpty(IParametricCurve2d curve)
		{
			ParametricCurveSequence2 seq = curve as ParametricCurveSequence2;
			if ( seq == null )
				return false;
			foreach ( IParametricCurve2d c in seq.Curves ) {
				if ( IsEmpty(c) == false )
					return false;
			}
			return true;
		}

		// samples of all parts without the points where they join; every part has at least nMinPart (three if it is closed)
		static VectorArray2d SampleParts(ParametricCurveSequence2 curves, double fSpacingLength, double fSpacingT, int nMinPart)
		{
			List<VectorArray2d> vecs = new List<VectorArray2d>();
			List<bool> closedParts = new List<bool>();
			foreach ( IParametricCurve2d c in curves.Curves ) {
				VectorArray2d vec = AutoSample(c, fSpacingLength, fSpacingT, Math.Max(nMinPart, MinSamples(c)));
				if ( vec.Count == 0 )
					continue;		// an empty sequence
				vecs.Add(vec);
				closedParts.Add(LacksEnd(c));
			}

			// The end of a part is the first point of the next one, so it is left out, except for the end of an open sequence.
			// The samples of a closed part do not hold its end, which is its first point again.
			int N = vecs.Count;
			int nTotal = 0;
			int[] counts = new int[N];
			bool bAddEnd = false;
			for ( int i = 0; i < N; ++i ) {
				bool bKeepEnd = (curves.IsClosed == false && i == N-1);
				counts[i] = (closedParts[i] || bKeepEnd) ? vecs[i].Count : vecs[i].Count - 1;
				bAddEnd = closedParts[i] && bKeepEnd && N > 1;		// a circle alone does not repeat its start
				nTotal += counts[i];
			}

			VectorArray2d final = new VectorArray2d(bAddEnd ? nTotal+1 : nTotal);
			int k = 0;
			for ( int i = 0; i < N; ++i ) {
				final.Set(k, counts[i], vecs[i]);
				k += counts[i];
			}
			if ( bAddEnd )
				final[k] = vecs[N-1][0];

			return final;
		}
	}
}
