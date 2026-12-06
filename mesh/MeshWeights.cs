using System;

namespace g3 
{
	public static class MeshWeights {

		// Exact normal power of two 2^exp for exp in [-1022, 1023] (netstandard2.0-compatible).
		static double Pow2(int exp)
		{
			long bits = (long)(exp + 1023) << 52;
			return BitConverter.Int64BitsToDouble(bits);
		}

		// IEEE 754 unbiased binary exponent of a finite positive normal double.
		static int ExactLog2(double x)
		{
			return (int)((BitConverter.DoubleToInt64Bits(x) >> 52) & 0x7FFL) - 1023;
		}

		static double ScaleByPow2(double x, int exp)
		{
			if (x == 0 || !MathUtil.IsFinite(x))
				return x;
			while (exp > 1022) {
				x *= Pow2(1022);
				exp -= 1022;
			}
			while (exp < -1022) {
				x *= Pow2(-1022);
				exp += 1022;
			}
			return x * Pow2(exp);
		}

		// Scale-safe unit direction of (to - from) and exact length expressed as scaledLen * 2^exp2
		// with scaledLen in [1, 2*sqrt(3)). Bit-for-bit invariant under 2^k scaling across the double range.
		static bool TryUnitDelta(Vector3d to, Vector3d from, out Vector3d unit, out double scaledLen, out int exp2)
		{
			unit = Vector3d.Zero;
			scaledLen = 0;
			exp2 = 0;
			if (!to.IsFinite || !from.IsFinite)
				return false;

			Vector3d d;
			int preShift = 0;
			if (to.MaxAbs > 1e300 || from.MaxAbs > 1e300) {
				d = (to * 0.25) - (from * 0.25);
				preShift = 2;
			} else {
				d = to - from;
			}

			double m = d.MaxAbs;
			if (m == 0 || !MathUtil.IsFinite(m))
				return false;

			if (m < 1e-290) {
				d *= Pow2(1000);
				preShift -= 1000;
				m = d.MaxAbs;
			}

			int e = ExactLog2(m);
			Vector3d ds = d * Pow2(-e);
			double len = ds.Length;
			if (!(len > 0) || !MathUtil.IsFinite(len))
				return false;

			unit = ds / len;
			scaledLen = len;
			exp2 = preShift + e;
			return true;
		}


		public static Vector3d OneRingCentroid(DMesh3 mesh, int vID) 
		{
			Vector3d Vi = mesh.GetVertex(vID);
			if (!Vi.IsFinite)
				return Vi;

			Vector3d vSum = Vector3d.Zero;
			int nCount = 0;
			foreach ( int nbr in mesh.VtxVerticesItr(vID) ) {
				Vector3d Vj = mesh.GetVertex(nbr);
				if (!Vj.IsFinite)
					return Vi;
				vSum += Vj;
				nCount++;
			}
			if (nCount == 0)
				return Vi;
			if (vSum.IsFinite) {
				double m = 1.0 / nCount;
				vSum.x *= m; vSum.y *= m; vSum.z *= m;
				if (vSum.IsFinite)
					return vSum;
			}

			// Overflow fallback for coordinates near double.MaxValue: scale by 2^-32, average relative to Vi, restore.
			double down = Pow2(-32);
			double up = Pow2(32);
			Vector3d viScaled = Vi * down;
			Vector3d dSum = Vector3d.Zero;
			nCount = 0;
			foreach ( int nbr in mesh.VtxVerticesItr(vID) ) {
				dSum += (mesh.GetVertex(nbr) * down) - viScaled;
				nCount++;
			}
			Vector3d scaledRes = (viScaled + dSum / nCount) * up;
			return scaledRes.IsFinite ? scaledRes : Vi;
		}


		// Compute cotan-weighted neighbour sum around a vertex.
		// These weights are numerically unstable if any of the triangles are degenerate.
		// We catch these problems and return input vertex as centroid
		// http://www.geometry.caltech.edu/pubs/DMSB_III.pdf
		public static Vector3d CotanCentroid(DMesh3 mesh, int v_i)
		{
			Vector3d Vi = mesh.GetVertex(v_i);
			if (!Vi.IsFinite)
				return Vi;

			bool needScaled = Vi.MaxAbs > 1e140;
			if (!needScaled) {
				foreach ( int nbr in mesh.VtxVerticesItr(v_i) ) {
					Vector3d Vj = mesh.GetVertex(nbr);
					if (!Vj.IsFinite)
						return Vi;
					if (Vj.MaxAbs > 1e140) {
						needScaled = true;
						break;
					}
				}
			}
			if (needScaled)
				return CotanCentroidScaled(mesh, v_i, Vi);

			Vector3d vSum = Vector3d.Zero;
			double wSum = 0;

			int v_j = DMesh3.InvalidID, opp_v1 = DMesh3.InvalidID, opp_v2 = DMesh3.InvalidID;
			int t1 = DMesh3.InvalidID, t2 = DMesh3.InvalidID;
			bool bAborted = false;
			foreach ( int eid in mesh.VtxEdgesItr(v_i) ) {
				opp_v1 = DMesh3.InvalidID;
				opp_v2 = DMesh3.InvalidID;
				mesh.GetVtxNbrhood(eid, v_i, ref v_j, ref opp_v1, ref opp_v2, ref t1, ref t2);
				if (opp_v1 == DMesh3.InvalidID) {
					bAborted = true;
					break;
				}
				Vector3d Vj = mesh.GetVertex(v_j);

				// VectorCot also returns 0 for a right angle, which is a valid weight, so test for a
				// degenerate triangle separately
				Vector3d Vo1 = mesh.GetVertex(opp_v1);
				Vector3d d1a = Vi - Vo1, d1b = Vj - Vo1;
				if ((d1a.MaxAbs > 0 && d1a.MaxAbs < 1e-140) || (d1b.MaxAbs > 0 && d1b.MaxAbs < 1e-140))
					return CotanCentroidScaled(mesh, v_i, Vi);
				Vector3d a1 = d1a.Normalized, b1 = d1b.Normalized;
				if ( a1.Cross(b1).LengthSquared < MathUtil.ZeroTolerance ) {
					bAborted = true;
					break;
				}
				double cot_alpha_ij = MathUtil.VectorCot(a1, b1);
				double w_ij = cot_alpha_ij;

				if ( opp_v2 != DMesh3.InvalidID ) {
					Vector3d Vo2 = mesh.GetVertex(opp_v2);
					Vector3d d2a = Vi - Vo2, d2b = Vj - Vo2;
					if ((d2a.MaxAbs > 0 && d2a.MaxAbs < 1e-140) || (d2b.MaxAbs > 0 && d2b.MaxAbs < 1e-140))
						return CotanCentroidScaled(mesh, v_i, Vi);
					Vector3d a2 = d2a.Normalized, b2 = d2b.Normalized;
					if ( a2.Cross(b2).LengthSquared < MathUtil.ZeroTolerance ) {
						bAborted = true;
						break;
					}
					double cot_beta_ij = MathUtil.VectorCot(a2, b2);
					w_ij += cot_beta_ij;
				}

				vSum += w_ij * Vj;
				wSum += w_ij;
			}
			if ( bAborted || !MathUtil.IsFinite(wSum) || Math.Abs(wSum) < MathUtil.ZeroTolerance )
				return Vi;
			Vector3d res = vSum / wSum;
			return res.IsFinite ? res : CotanCentroidScaled(mesh, v_i, Vi);
		}

		static Vector3d CotanCentroidScaled(DMesh3 mesh, int v_i, Vector3d Vi)
		{
			bool useScale = Vi.MaxAbs > 1e280;
			foreach ( int nbr in mesh.VtxVerticesItr(v_i) ) {
				Vector3d Vj = mesh.GetVertex(nbr);
				if (!Vj.IsFinite)
					return Vi;
				if (Vj.MaxAbs > 1e280)
					useScale = true;
			}

			double down = useScale ? Pow2(-48) : 1.0;
			Vector3d viBase = useScale ? (Vi * down) : Vi;
			Vector3d dSum = Vector3d.Zero;
			double wSum = 0;

			int v_j = DMesh3.InvalidID, opp_v1 = DMesh3.InvalidID, opp_v2 = DMesh3.InvalidID;
			int t1 = DMesh3.InvalidID, t2 = DMesh3.InvalidID;
			bool bAborted = false;
			foreach ( int eid in mesh.VtxEdgesItr(v_i) ) {
				opp_v1 = DMesh3.InvalidID;
				opp_v2 = DMesh3.InvalidID;
				mesh.GetVtxNbrhood(eid, v_i, ref v_j, ref opp_v1, ref opp_v2, ref t1, ref t2);
				if (opp_v1 == DMesh3.InvalidID) {
					bAborted = true;
					break;
				}
				Vector3d Vj = mesh.GetVertex(v_j);
				Vector3d Vo1 = mesh.GetVertex(opp_v1);
				if (!TryUnitDelta(Vi, Vo1, out Vector3d a1, out _, out _) ||
					!TryUnitDelta(Vj, Vo1, out Vector3d b1, out _, out _)) {
					bAborted = true;
					break;
				}
				double sin1 = a1.Cross(b1).Length;
				if (sin1 * sin1 < MathUtil.ZeroTolerance) {
					bAborted = true;
					break;
				}
				double w_ij = a1.Dot(b1) / sin1;

				if ( opp_v2 != DMesh3.InvalidID ) {
					Vector3d Vo2 = mesh.GetVertex(opp_v2);
					if (!TryUnitDelta(Vi, Vo2, out Vector3d a2, out _, out _) ||
						!TryUnitDelta(Vj, Vo2, out Vector3d b2, out _, out _)) {
						bAborted = true;
						break;
					}
					double sin2 = a2.Cross(b2).Length;
					if (sin2 * sin2 < MathUtil.ZeroTolerance) {
						bAborted = true;
						break;
					}
					w_ij += a2.Dot(b2) / sin2;
				}

				Vector3d delta = useScale ? ((Vj * down) - viBase) : (Vj - Vi);
				dSum += w_ij * delta;
				wSum += w_ij;
			}
			if ( bAborted || !MathUtil.IsFinite(wSum) || Math.Abs(wSum) < MathUtil.ZeroTolerance || !dSum.IsFinite )
				return Vi;
			Vector3d res = useScale ? ((viBase + dSum / wSum) * Pow2(48)) : (Vi + dSum / wSum);
			return res.IsFinite ? res : Vi;
		}


		// from http://www.geometry.caltech.edu/pubs/DMSB_III.pdf
		public static double VoronoiArea(DMesh3 mesh, int v_i)
		{
			double areaSum = 0;
			Vector3d Vi = mesh.GetVertex(v_i);
			if (!Vi.IsFinite)
				return 0;

			foreach ( int tid in mesh.VtxTrianglesItr(v_i) ) {
				Index3i t = mesh.GetTriangle(tid);
				int ti = (t[0] == v_i) ? 0 : ( (t[1] == v_i) ? 1 : 2 );
				Vector3d Vj = mesh.GetVertex( t[ (ti+1)%3 ] );
				Vector3d Vk = mesh.GetVertex( t[ (ti+2)%3 ] );
				if (!Vj.IsFinite || !Vk.IsFinite)
					continue;

				Vector3d Vij = Vj - Vi;
				Vector3d Vik = Vk - Vi;
				Vector3d Vjk = Vk - Vj;
				double m1 = Vij.MaxAbs, m2 = Vik.MaxAbs, m3 = Vjk.MaxAbs;
				if (!Vij.IsFinite || !Vik.IsFinite || !Vjk.IsFinite
					|| m1 == 0 || m2 == 0 || m3 == 0
					|| m1 < 1e-70 || m2 < 1e-70 || m3 < 1e-70
					|| m1 > 1e70 || m2 > 1e70 || m3 > 1e70) {
					areaSum += VoronoiTriangleAreaScaled(Vi, Vj, Vk);
					continue;
				}

				if ( MathUtil.IsObtuse(Vi, Vj, Vk) ) {
					double areaT = 0.5 * Vij.Cross(Vik).Length;		// triangle area, from the unnormalized edges
					Vij.Normalize(); Vik.Normalize();
					if ( Vector3d.AngleR(Vij, Vik) > MathUtil.HalfPI )
						areaSum += (areaT * 0.5);   // obtuse at v_i
					else
						areaSum += (areaT * 0.25);	// not obtuse
				} else {
					// voronoi area
					Vector3d Vji = Vi - Vj;
					double dist_ji = Vji.Normalize();
					Vector3d Vki = Vi - Vk;
					double dist_ki = Vki.Normalize();
					Vector3d Vkj = (Vj - Vk).Normalized;

					double cot_alpha_ij = MathUtil.VectorCot(Vki, Vkj);
					double cot_alpha_ik = MathUtil.VectorCot(Vji, -Vkj);
					double a1 = dist_ji * dist_ji * cot_alpha_ij * 0.125;
					double a2 = dist_ki * dist_ki * cot_alpha_ik * 0.125;
					if (MathUtil.IsFinite(a1) && MathUtil.IsFinite(a2)) {
						areaSum += a1;
						areaSum += a2;
					}
				}
			}
			return areaSum;
		}

		static double VoronoiTriangleAreaScaled(Vector3d Vi, Vector3d Vj, Vector3d Vk)
		{
			if (!TryUnitDelta(Vj, Vi, out Vector3d u1, out double len1, out int exp1) ||
				!TryUnitDelta(Vk, Vi, out Vector3d u2, out double len2, out int exp2))
				return 0;

			double sin_i = u1.Cross(u2).Length;
			if (!(sin_i > 0) || !MathUtil.IsFinite(sin_i))
				return 0;

			double cos_i = u1.Dot(u2);
			double dblAreaMant = len1 * len2 * sin_i;
			int areaExp = exp1 + exp2;

			// Angle at j is obtuse iff r2*cos_i > r1; angle at k is obtuse iff r1*cos_i > r2.
			double c1 = 0.0, c2 = 0.0;
			bool obtuseAtI = cos_i < 0;
			bool obtuseOther = false;
			if (cos_i > 0) {
				c1 = ScaleByPow2((len1 / len2) * cos_i, exp1 - exp2);
				c2 = ScaleByPow2((len2 / len1) * cos_i, exp2 - exp1);
				obtuseOther = !(c1 <= 1.0) || !(c2 <= 1.0);
			}

			double scaledArea;
			if (obtuseAtI) {
				scaledArea = 0.25 * dblAreaMant;
			} else if (obtuseOther) {
				scaledArea = 0.125 * dblAreaMant;
			} else {
				// Factored non-obtuse Voronoi region: (r1*r2 / (8*sin_i)) * ((1 - c1) + (1 - c2)).
				double bracket = (1.0 - c1) + (1.0 - c2);
				scaledArea = (len1 * len2 / (8.0 * sin_i)) * bracket;
				if (!MathUtil.IsFinite(scaledArea) || scaledArea < 0)
					return 0;
				double triAreaMant = 0.5 * dblAreaMant;
				if (scaledArea > triAreaMant)
					scaledArea = triAreaMant;
			}

			double triContrib = ScaleByPow2(scaledArea, areaExp);
			return MathUtil.IsFinite(triContrib) ? triContrib : 0;
		}


		// http://128.148.32.110/courses/cs224/papers/mean_value.pdf
		public static Vector3d MeanValueCentroid(DMesh3 mesh, int v_i)
		{
			Vector3d Vi = mesh.GetVertex(v_i);
			if (!Vi.IsFinite)
				return Vi;

			double maxCoord = Vi.MaxAbs;
			double maxEdge = 0;
			double minNonZeroEdge = double.PositiveInfinity;
			bool hasEdge = false;
			foreach ( int nbr in mesh.VtxVerticesItr(v_i) ) {
				Vector3d Vj = mesh.GetVertex(nbr);
				if (!Vj.IsFinite)
					return Vi;
				double mc = Vj.MaxAbs;
				if (mc > maxCoord)
					maxCoord = mc;
				Vector3d d = Vj - Vi;
				if (!d.IsFinite) {
					maxEdge = double.PositiveInfinity;
				} else {
					double md = d.MaxAbs;
					if (md > maxEdge)
						maxEdge = md;
					if (md > 0 && md < minNonZeroEdge)
						minNonZeroEdge = md;
				}
				hasEdge = true;
			}
			if (!hasEdge)
				return Vi;

			// Use the scaled path only when coordinates or edge lengths leave the safe upstream range
			// (upstream skips len < 1e-8 and returns Vi when wSum < 1e-8, breaking around scale 1e+-12 and beyond).
			if (maxCoord > 1e10 || (maxEdge > 0 && (maxEdge < 1e-6 || maxEdge > 1e6)) || minNonZeroEdge < 1e-140)
				return MeanValueCentroidScaled(mesh, v_i, Vi);

			Vector3d vSum = Vector3d.Zero;
			double wSum = 0;

			int v_j = DMesh3.InvalidID, opp_v1 = DMesh3.InvalidID, opp_v2 = DMesh3.InvalidID;
			int t1 = DMesh3.InvalidID, t2 = DMesh3.InvalidID;
			foreach ( int eid in mesh.VtxEdgesItr(v_i) ) {
				opp_v1 = DMesh3.InvalidID;
				opp_v2 = DMesh3.InvalidID;
				mesh.GetVtxNbrhood(eid, v_i, ref v_j, ref opp_v1, ref opp_v2, ref t1, ref t2);
				if (opp_v1 == DMesh3.InvalidID)
					return Vi;

				Vector3d Vj = mesh.GetVertex(v_j);
				Vector3d vVj = (Vj - Vi);
				double len_vVj = vVj.Normalize();
				// [RMS] is this the right thing to do? if vertices are coincident,
				//   weight of this vertex should be very high!
				if ( len_vVj < MathUtil.ZeroTolerance )
					continue;
				Vector3d vVdelta = (mesh.GetVertex(opp_v1) - Vi).Normalized;
				double w_ij = VectorTanHalfAngle(vVj, vVdelta);

				if ( opp_v2 != DMesh3.InvalidID ) {
					Vector3d vVgamma = (mesh.GetVertex(opp_v2) - Vi).Normalized;
					w_ij += VectorTanHalfAngle(vVj, vVgamma);
				}

				w_ij /= len_vVj;

				vSum += w_ij * Vj;
				wSum += w_ij;
			}
			if ( !MathUtil.IsFinite(wSum) || wSum < MathUtil.ZeroTolerance )
				return Vi;
			Vector3d res = vSum / wSum;
			return res.IsFinite ? res : MeanValueCentroidScaled(mesh, v_i, Vi);
		}

		static Vector3d MeanValueCentroidScaled(DMesh3 mesh, int v_i, Vector3d Vi)
		{
			// Pass 1: find exact power-of-two scale of the shortest non-coincident incident edge.
			int minExp = int.MaxValue;
			int edgeCount = 0;
			int v_j = DMesh3.InvalidID, opp_v1 = DMesh3.InvalidID, opp_v2 = DMesh3.InvalidID;
			int t1 = DMesh3.InvalidID, t2 = DMesh3.InvalidID;
			foreach ( int eid in mesh.VtxEdgesItr(v_i) ) {
				opp_v1 = DMesh3.InvalidID;
				opp_v2 = DMesh3.InvalidID;
				mesh.GetVtxNbrhood(eid, v_i, ref v_j, ref opp_v1, ref opp_v2, ref t1, ref t2);
				if (opp_v1 == DMesh3.InvalidID)
					return Vi;
				Vector3d Vj = mesh.GetVertex(v_j);
				if (!Vj.IsFinite)
					return Vi;
				if (!TryUnitDelta(Vj, Vi, out _, out _, out int exp2))
					continue; // skip coincident edge, matching upstream
				if (exp2 < minExp)
					minExp = exp2;
				edgeCount++;
			}
			if (edgeCount == 0)
				return Vi;

			// Pass 2: accumulate dimensionless numerator sum(tau_ij * u_j) and dimensionless denominator
			// sum(tau_ij / (len_j / 2^minExp)), then restore scale 2^minExp once.
			Vector3d dSum = Vector3d.Zero;
			double wSum = 0;
			foreach ( int eid in mesh.VtxEdgesItr(v_i) ) {
				opp_v1 = DMesh3.InvalidID;
				opp_v2 = DMesh3.InvalidID;
				mesh.GetVtxNbrhood(eid, v_i, ref v_j, ref opp_v1, ref opp_v2, ref t1, ref t2);

				Vector3d Vj = mesh.GetVertex(v_j);
				if (!TryUnitDelta(Vj, Vi, out Vector3d vVj, out double scaledLen, out int exp2))
					continue;

				double tau_ij;
				if (TryUnitDelta(mesh.GetVertex(opp_v1), Vi, out Vector3d vVdelta, out _, out _)) {
					if (!TryTanHalfAngle(vVj, vVdelta, out double tan1))
						return Vi;
					tau_ij = tan1;
				} else {
					tau_ij = 1.0; // matches upstream VectorTanHalfAngle(vVj, Zero) == 1
				}

				if ( opp_v2 != DMesh3.InvalidID ) {
					if (TryUnitDelta(mesh.GetVertex(opp_v2), Vi, out Vector3d vVgamma, out _, out _)) {
						if (!TryTanHalfAngle(vVj, vVgamma, out double tan2))
							return Vi;
						tau_ij += tan2;
					} else {
						tau_ij += 1.0;
					}
				}

				int deltaExp = exp2 - minExp;
				double invRelLen = (deltaExp > 1022) ? 0.0 : (1.0 / (scaledLen * Pow2(deltaExp)));

				dSum += tau_ij * vVj;
				wSum += tau_ij * invRelLen;
			}
			if (!(wSum > 0) || !MathUtil.IsFinite(wSum) || !dSum.IsFinite)
				return Vi;

			Vector3d ratio = dSum / wSum;
			if (!ratio.IsFinite)
				return Vi;

			Vector3d res;
			if (Vi.MaxAbs > 1e300 || minExp > 1000) {
				double down = Pow2(-4);
				Vector3d scaled = (Vi * down) + new Vector3d(
					ScaleByPow2(ratio.x, minExp - 4),
					ScaleByPow2(ratio.y, minExp - 4),
					ScaleByPow2(ratio.z, minExp - 4));
				res = scaled * Pow2(4);
			} else {
				res = Vi + new Vector3d(
					ScaleByPow2(ratio.x, minExp),
					ScaleByPow2(ratio.y, minExp),
					ScaleByPow2(ratio.z, minExp));
			}
			return res.IsFinite ? res : Vi;
		}

		// Cancellation-free tan(theta / 2) for unit vectors; returns false on 180-degree degeneracy.
		static bool TryTanHalfAngle(Vector3d a, Vector3d b, out double tanHalf)
		{
			tanHalf = 0;
			if (!a.IsFinite || !b.IsFinite)
				return false;
			double cosAngle = a.Dot(b);
			double sinAngle = a.Cross(b).Length;
			if (cosAngle >= 0) {
				tanHalf = sinAngle / (1.0 + cosAngle);
				return MathUtil.IsFinite(tanHalf);
			}
			if (sinAngle <= 1e-12)
				return false;
			tanHalf = (1.0 - cosAngle) / sinAngle;
			return MathUtil.IsFinite(tanHalf);
		}

		// tan(theta/2) = +/- sqrt( (1-cos(theta)) / (1+cos(theta)) )
		// (in context above we never want negative value!)
		public static double VectorTanHalfAngle(Vector3d a, Vector3d b) {
			if (!a.IsFinite || !b.IsFinite)
				return 0;
			double cosAngle = a.Dot(b);
			// Only for near-unit inputs near 0 or pi (where 1 +/- cosAngle cancels) use the sin/(1+cos) form.
			if (Math.Abs(cosAngle) > 0.999999999999) {
				double lenA2 = a.LengthSquared;
				double lenB2 = b.LengthSquared;
				if (Math.Abs(lenA2 - 1.0) < 1e-12 && Math.Abs(lenB2 - 1.0) < 1e-12) {
					double sinAngle = a.Cross(b).Length;
					if (cosAngle >= 0) {
						double t = sinAngle / (1.0 + cosAngle);
						return MathUtil.IsFinite(t) ? t : 0;
					}
					if (sinAngle == 0)
						return Math.Sqrt(double.MaxValue);
					double val = (1.0 - cosAngle) / sinAngle;
					return MathUtil.IsFinite(val) ? val : Math.Sqrt(double.MaxValue);
				}
			}
			double sqr = (1 - cosAngle) / (1 + cosAngle);
			sqr = MathUtil.Clamp(sqr, 0, Double.MaxValue);
			return Math.Sqrt(sqr);
		}


	}
}
