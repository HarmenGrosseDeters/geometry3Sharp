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
				Vector3d Vo1 = mesh.GetVertex(opp_v1);
				if (!Vj.IsFinite || !Vo1.IsFinite)
					return Vi;

				// VectorCot also returns 0 for a right angle, which is a valid weight, so test for a
				// degenerate triangle separately
				Vector3d d1a = Vi - Vo1, d1b = Vj - Vo1;
				Vector3d a1 = d1a.Normalized, b1 = d1b.Normalized;
				if (!d1a.IsFinite || !d1b.IsFinite
					|| (d1a != Vector3d.Zero && a1 == Vector3d.Zero)
					|| (d1b != Vector3d.Zero && b1 == Vector3d.Zero))
					return CotanCentroidScaled(mesh, v_i, Vi);
				if ( a1.Cross(b1).LengthSquared < MathUtil.ZeroTolerance ) {
					bAborted = true;
					break;
				}
				double cot_alpha_ij = MathUtil.VectorCot(a1, b1);
				double w_ij = cot_alpha_ij;

				if ( opp_v2 != DMesh3.InvalidID ) {
					Vector3d Vo2 = mesh.GetVertex(opp_v2);
					if (!Vo2.IsFinite)
						return Vi;
					Vector3d d2a = Vi - Vo2, d2b = Vj - Vo2;
					Vector3d a2 = d2a.Normalized, b2 = d2b.Normalized;
					if (!d2a.IsFinite || !d2b.IsFinite
						|| (d2a != Vector3d.Zero && a2 == Vector3d.Zero)
						|| (d2b != Vector3d.Zero && b2 == Vector3d.Zero))
						return CotanCentroidScaled(mesh, v_i, Vi);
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
			if ( bAborted )
				return Vi;
			if ( !MathUtil.IsFinite(wSum) || !vSum.IsFinite )
				return CotanCentroidScaled(mesh, v_i, Vi);
			if ( Math.Abs(wSum) < MathUtil.ZeroTolerance )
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
				if (!Vij.IsFinite || !Vik.IsFinite || !Vjk.IsFinite) {
					areaSum += VoronoiTriangleAreaScaled(Vi, Vj, Vk);
					continue;
				}
				if (Vij == Vector3d.Zero || Vik == Vector3d.Zero || Vjk == Vector3d.Zero)
					continue;

				if ( MathUtil.IsObtuse(Vi, Vj, Vk) ) {
					double areaT = 0.5 * Vij.Cross(Vik).Length;		// triangle area, from the unnormalized edges
					if (!MathUtil.IsFinite(areaT) || areaT == 0) {
						areaSum += VoronoiTriangleAreaScaled(Vi, Vj, Vk);
						continue;
					}
					Vij.Normalize(); Vik.Normalize();
					if (Vij == Vector3d.Zero || Vik == Vector3d.Zero) {
						areaSum += VoronoiTriangleAreaScaled(Vi, Vj, Vk);
						continue;
					}
					// (obtuse at v_i by the test IsObtuse makes: an angle that only rounds to past a right one has half the area
					//  as its region, not the quarter of an acute corner)
					if ( Vi.DistanceSquared(Vj) + Vi.DistanceSquared(Vk) < Vj.DistanceSquared(Vk) )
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
					if (dist_ji == 0 || dist_ki == 0 || Vkj == Vector3d.Zero
						|| !MathUtil.IsFinite(dist_ji) || !MathUtil.IsFinite(dist_ki)) {
						areaSum += VoronoiTriangleAreaScaled(Vi, Vj, Vk);
						continue;
					}

					double cot_alpha_ij = MathUtil.VectorCot(Vki, Vkj);
					double cot_alpha_ik = MathUtil.VectorCot(Vji, -Vkj);
					double a1 = dist_ji * dist_ji * cot_alpha_ij * 0.125;
					double a2 = dist_ki * dist_ki * cot_alpha_ik * 0.125;
					if (!MathUtil.IsFinite(a1) || !MathUtil.IsFinite(a2) || (a1 == 0 && a2 == 0)) {
						areaSum += VoronoiTriangleAreaScaled(Vi, Vj, Vk);
						continue;
					}
					areaSum += a1;
					areaSum += a2;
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


		// Scale-relative normalization matching Vector3d.Normalized's exact arithmetic
		// while scaling the zero-flush threshold by the local 1-ring max edge length.
		static Vector3d NormalizeRelative(Vector3d d, double normTol)
		{
			double length = d.Length;
			if (length > normTol) {
				double invLength = 1.0 / length;
				return new Vector3d(d.x * invLength, d.y * invLength, d.z * invLength);
			}
			return Vector3d.Zero;
		}

		// Returns (s * 2^e) / (maxS * 2^maxE) without overflow or underflow; maxS > 0.
		static double ScaledRatio(double s, int e, double maxS, int maxE)
		{
			int diff = e - maxE;
			if (diff < -1000)
				return 0.0;
			if (diff > 1000)
				return double.PositiveInfinity;
			return ScaleByPow2(s / maxS, diff);
		}

		// http://128.148.32.110/courses/cs224/papers/mean_value.pdf
		public static Vector3d MeanValueCentroid(DMesh3 mesh, int v_i)
		{
			Vector3d Vi = mesh.GetVertex(v_i);
			if (!Vi.IsFinite)
				return Vi;

			// Pass 1: find the longest incident edge L_max in the 1-ring so every
			// degeneracy, normalization, and weight-sum cutoff scales homogeneously with 2^k.
			double maxLen = 0;
			bool hasNonCoincident = false;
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
				Vector3d dVj = Vj - Vi;
				if (!dVj.IsFinite)
					return MeanValueCentroidScaled(mesh, v_i, Vi);
				double maxAbs = dVj.MaxAbs;
				if (maxAbs == 0)
					continue;
				hasNonCoincident = true;
				if (maxAbs > 1e150)
					return MeanValueCentroidScaled(mesh, v_i, Vi);
				double len = dVj.Length;
				if (!MathUtil.IsFinite(len))
					return MeanValueCentroidScaled(mesh, v_i, Vi);
				if (len > maxLen)
					maxLen = len;
			}
			if (!hasNonCoincident)
				return Vi;
			if (maxLen < 1e-130 || maxLen > 1e150)
				return MeanValueCentroidScaled(mesh, v_i, Vi);

			double edgeTol = MathUtil.ZeroTolerance * maxLen;
			double normTol = MathUtil.Epsilon * maxLen;

			Vector3d vSum = Vector3d.Zero;
			double wSum = 0;
			foreach ( int eid in mesh.VtxEdgesItr(v_i) ) {
				opp_v1 = DMesh3.InvalidID;
				opp_v2 = DMesh3.InvalidID;
				mesh.GetVtxNbrhood(eid, v_i, ref v_j, ref opp_v1, ref opp_v2, ref t1, ref t2);
				if (opp_v1 == DMesh3.InvalidID)
					return Vi;

				Vector3d Vj = mesh.GetVertex(v_j);
				Vector3d Vo1 = mesh.GetVertex(opp_v1);
				if (!Vj.IsFinite || !Vo1.IsFinite)
					return Vi;
				Vector3d dVj = Vj - Vi;
				if (dVj == Vector3d.Zero)
					continue; // skip coincident edge, matching upstream

				Vector3d vVj = dVj;
				double len_vVj = vVj.Normalize(0.0);
				if (!MathUtil.IsFinite(len_vVj))
					return MeanValueCentroidScaled(mesh, v_i, Vi);
				if (len_vVj < edgeTol)
					continue; // skip near-duplicate edge relative to L_max

				Vector3d dDelta = Vo1 - Vi;
				if (!dDelta.IsFinite || dDelta.MaxAbs > 1e150)
					return MeanValueCentroidScaled(mesh, v_i, Vi);
				Vector3d vVdelta = NormalizeRelative(dDelta, normTol);
				double w_ij = VectorTanHalfAngle(vVj, vVdelta);

				if ( opp_v2 != DMesh3.InvalidID ) {
					Vector3d Vo2 = mesh.GetVertex(opp_v2);
					if (!Vo2.IsFinite)
						return Vi;
					Vector3d dGamma = Vo2 - Vi;
					if (!dGamma.IsFinite || dGamma.MaxAbs > 1e150)
						return MeanValueCentroidScaled(mesh, v_i, Vi);
					Vector3d vVgamma = NormalizeRelative(dGamma, normTol);
					w_ij += VectorTanHalfAngle(vVj, vVgamma);
				}

				w_ij /= len_vVj;

				Vector3d term = w_ij * Vj;
				if (w_ij > 0 && ((Vj.x != 0 && Math.Abs(term.x) < 1e-300) ||
				                 (Vj.y != 0 && Math.Abs(term.y) < 1e-300) ||
				                 (Vj.z != 0 && Math.Abs(term.z) < 1e-300)))
					return MeanValueCentroidScaled(mesh, v_i, Vi);

				vSum += term;
				wSum += w_ij;
			}
			// Keep MeanValueCentroidScaled strictly for non-finite, overflow, and underflow;
			// return Vi directly when the finite dimensionless weight sum wSum * L_max < 1e-8.
			if (!MathUtil.IsFinite(wSum) || !vSum.IsFinite)
				return MeanValueCentroidScaled(mesh, v_i, Vi);
			double dimlessWSum = wSum * maxLen;
			if (!MathUtil.IsFinite(dimlessWSum))
				return MeanValueCentroidScaled(mesh, v_i, Vi);
			if (dimlessWSum < MathUtil.ZeroTolerance)
				return Vi;
			Vector3d res = vSum / wSum;
			return res.IsFinite ? res : MeanValueCentroidScaled(mesh, v_i, Vi);
		}

		static Vector3d MeanValueCentroidScaled(DMesh3 mesh, int v_i, Vector3d Vi)
		{
			// Pass 1: find the longest non-coincident incident edge (maxScaledLen * 2^maxExp).
			double maxScaledLen = 0;
			int maxExp = int.MinValue;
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
				if (!TryUnitDelta(Vj, Vi, out _, out double scaledLen, out int exp2))
					continue; // skip coincident edge, matching upstream
				if (edgeCount == 0 || ScaledRatio(scaledLen, exp2, maxScaledLen, maxExp) > 1.0) {
					maxScaledLen = scaledLen;
					maxExp = exp2;
				}
				edgeCount++;
			}
			if (edgeCount == 0)
				return Vi;

			// Pass 2: accumulate dimensionless numerator sum(tau_ij * u_j) and dimensionless denominator
			// sum(tau_ij / (len_j / 2^maxExp)), then restore scale 2^maxExp once.
			Vector3d dSum = Vector3d.Zero;
			double wSum = 0;
			foreach ( int eid in mesh.VtxEdgesItr(v_i) ) {
				opp_v1 = DMesh3.InvalidID;
				opp_v2 = DMesh3.InvalidID;
				mesh.GetVtxNbrhood(eid, v_i, ref v_j, ref opp_v1, ref opp_v2, ref t1, ref t2);

				Vector3d Vj = mesh.GetVertex(v_j);
				if (!TryUnitDelta(Vj, Vi, out Vector3d vVj, out double scaledLen, out int exp2))
					continue;
				if (ScaledRatio(scaledLen, exp2, maxScaledLen, maxExp) < MathUtil.ZeroTolerance)
					continue;

				double tau_ij;
				Vector3d Vo1 = mesh.GetVertex(opp_v1);
				if (!Vo1.IsFinite)
					return Vi;
				if (TryUnitDelta(Vo1, Vi, out Vector3d vVdelta, out double oppS1, out int oppE1) &&
				    ScaledRatio(oppS1, oppE1, maxScaledLen, maxExp) > MathUtil.Epsilon) {
					if (!TryTanHalfAngle(vVj, vVdelta, out double tan1))
						return Vi;
					tau_ij = tan1;
				} else {
					tau_ij = 1.0; // matches upstream VectorTanHalfAngle(vVj, Zero) == 1
				}

				if ( opp_v2 != DMesh3.InvalidID ) {
					Vector3d Vo2 = mesh.GetVertex(opp_v2);
					if (!Vo2.IsFinite)
						return Vi;
					if (TryUnitDelta(Vo2, Vi, out Vector3d vVgamma, out double oppS2, out int oppE2) &&
					    ScaledRatio(oppS2, oppE2, maxScaledLen, maxExp) > MathUtil.Epsilon) {
						if (!TryTanHalfAngle(vVj, vVgamma, out double tan2))
							return Vi;
						tau_ij += tan2;
					} else {
						tau_ij += 1.0;
					}
				}

				int deltaExp = exp2 - maxExp;
				double invRelLen = 1.0 / (scaledLen * Pow2(deltaExp));

				dSum += tau_ij * vVj;
				wSum += tau_ij * invRelLen;
			}
			if (!MathUtil.IsFinite(wSum) || !dSum.IsFinite || wSum * maxScaledLen < MathUtil.ZeroTolerance)
				return Vi;

			Vector3d ratio = dSum / wSum;
			if (!ratio.IsFinite)
				return Vi;

			Vector3d res;
			if (Vi.MaxAbs > 1e300 || maxExp > 1000) {
				double down = Pow2(-4);
				Vector3d scaled = (Vi * down) + new Vector3d(
					ScaleByPow2(ratio.x, maxExp - 4),
					ScaleByPow2(ratio.y, maxExp - 4),
					ScaleByPow2(ratio.z, maxExp - 4));
				res = scaled * Pow2(4);
			} else {
				res = Vi + new Vector3d(
					ScaleByPow2(ratio.x, maxExp),
					ScaleByPow2(ratio.y, maxExp),
					ScaleByPow2(ratio.z, maxExp));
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
