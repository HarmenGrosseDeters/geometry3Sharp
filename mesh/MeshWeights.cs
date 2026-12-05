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

		static Vector3d ScaleByPow2(Vector3d v, int exp)
		{
			return new Vector3d(ScaleByPow2(v.x, exp), ScaleByPow2(v.y, exp), ScaleByPow2(v.z, exp));
		}

		// Scale-safe unit direction of (to - from) and exact length expressed as scaledLen * 2^exp2
		// with scaledLen in [1, sqrt(3)]. Bit-for-bit invariant under 2^k scaling across the double range.
		static bool TryUnitDelta(Vector3d to, Vector3d from, out Vector3d unit, out double scaledLen, out int exp2)
		{
			unit = Vector3d.Zero;
			scaledLen = 0;
			exp2 = 0;
			if (!to.IsFinite || !from.IsFinite)
				return false;

			Vector3d d;
			int preShift = 0;
			if (to.MaxAbs > 1e150 || from.MaxAbs > 1e150) {
				double down = Pow2(-512);
				d = (to * down) - (from * down);
				preShift = 512;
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

			bool useScale = Vi.MaxAbs > 1e150;
			Vector3d dSum = Vector3d.Zero;
			int nCount = 0;
			if (!useScale) {
				foreach ( int nbr in mesh.VtxVerticesItr(vID) ) {
					Vector3d Vj = mesh.GetVertex(nbr);
					if (!Vj.IsFinite)
						return Vi;
					if (Vj.MaxAbs > 1e150) {
						useScale = true;
						break;
					}
					dSum += Vj - Vi;
					nCount++;
				}
			}
			if (useScale) {
				double down = Pow2(-512);
				double up = Pow2(512);
				Vector3d viScaled = Vi * down;
				dSum = Vector3d.Zero;
				nCount = 0;
				foreach ( int nbr in mesh.VtxVerticesItr(vID) ) {
					Vector3d Vj = mesh.GetVertex(nbr);
					if (!Vj.IsFinite)
						return Vi;
					dSum += (Vj * down) - viScaled;
					nCount++;
				}
				if (nCount == 0)
					return Vi;
				Vector3d scaledRes = (viScaled + dSum / nCount) * up;
				return scaledRes.IsFinite ? scaledRes : Vi;
			}
			if (nCount == 0)
				return Vi;
			Vector3d res = Vi + dSum / nCount;
			return res.IsFinite ? res : Vi;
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

			bool useScale = Vi.MaxAbs > 1e140;
			if (!useScale) {
				foreach ( int nbr in mesh.VtxVerticesItr(v_i) ) {
					Vector3d Vj = mesh.GetVertex(nbr);
					if (!Vj.IsFinite)
						return Vi;
					if (Vj.MaxAbs > 1e140) {
						useScale = true;
						break;
					}
				}
			}

			double down = useScale ? Pow2(-512) : 1.0;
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
				// VectorCot also returns 0 for a right angle, which is a valid weight, so test for a
				// degenerate triangle separately using scale-free unit vectors.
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
			Vector3d res = useScale ? ((viBase + dSum / wSum) * Pow2(512)) : (Vi + dSum / wSum);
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

				Vector3d e1, e2, e3;
				int preShift = 0;
				if (Vi.MaxAbs > 1e150 || Vj.MaxAbs > 1e150 || Vk.MaxAbs > 1e150) {
					double down = Pow2(-512);
					Vector3d si = Vi * down, sj = Vj * down, sk = Vk * down;
					e1 = sj - si;
					e2 = sk - si;
					e3 = sk - sj;
					preShift = 512;
				} else {
					e1 = Vj - Vi;
					e2 = Vk - Vi;
					e3 = Vk - Vj;
				}

				double m = Math.Max(e1.MaxAbs, e2.MaxAbs);
				if (m == 0 || !MathUtil.IsFinite(m))
					continue;
				if (m < 1e-290) {
					double lift = Pow2(1000);
					e1 *= lift; e2 *= lift; e3 *= lift;
					preShift -= 1000;
					m = Math.Max(e1.MaxAbs, e2.MaxAbs);
				}

				int e = ExactLog2(m);
				double inv = Pow2(-e);
				Vector3d u1 = e1 * inv;
				Vector3d u2 = e2 * inv;
				Vector3d u3 = e3 * inv;

				double dblArea = u1.Cross(u2).Length;
				if (!(dblArea > 0) || !MathUtil.IsFinite(dblArea))
					continue;

				double dot_i = u1.Dot(u2);
				double dot_j = (-u1).Dot(u3);
				double dot_k = u2.Dot(u3);

				double scaledArea;
				if (dot_i < 0 || dot_j < 0 || dot_k < 0) {
					// Obtuse triangle: half area if obtuse at v_i, quarter area otherwise.
					scaledArea = (dot_i < 0) ? (0.25 * dblArea) : (0.125 * dblArea);
				} else {
					// Non-obtuse Voronoi region: (|e1|^2 * cot(k) + |e2|^2 * cot(j)) / 8.
					scaledArea = (u1.LengthSquared * (dot_k / dblArea) + u2.LengthSquared * (dot_j / dblArea)) * 0.125;
					if (!MathUtil.IsFinite(scaledArea) || scaledArea < 0)
						continue;
					double triArea = 0.5 * dblArea;
					if (scaledArea > triArea)
						scaledArea = triArea;
				}

				int totalExp = preShift + e;
				double triContrib = ScaleByPow2(scaledArea, 2 * totalExp);
				if (MathUtil.IsFinite(triContrib))
					areaSum += triContrib;
			}
			return areaSum;
		}


		// http://128.148.32.110/courses/cs224/papers/mean_value.pdf
		public static Vector3d MeanValueCentroid(DMesh3 mesh, int v_i)
		{
			Vector3d Vi = mesh.GetVertex(v_i);
			if (!Vi.IsFinite)
				return Vi;

			// Pass 1: find exact power-of-two scale of the shortest incident edge and detect coincident/non-finite neighbours.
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
				if (!TryUnitDelta(Vj, Vi, out _, out _, out int exp2))
					return Vi;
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
					return Vi;

				if (!TryUnitDelta(mesh.GetVertex(opp_v1), Vi, out Vector3d vVdelta, out _, out _))
					return Vi;
				if (!TryTanHalfAngle(vVj, vVdelta, out double tan1))
					return Vi;
				double tau_ij = tan1;

				if ( opp_v2 != DMesh3.InvalidID ) {
					if (!TryUnitDelta(mesh.GetVertex(opp_v2), Vi, out Vector3d vVgamma, out _, out _))
						return Vi;
					if (!TryTanHalfAngle(vVj, vVgamma, out double tan2))
						return Vi;
					tau_ij += tan2;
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
			if (Vi.MaxAbs > 1e150 || minExp > 500) {
				double down = Pow2(-512);
				Vector3d scaled = (Vi * down) + ScaleByPow2(ratio, minExp - 512);
				res = scaled * Pow2(512);
			} else {
				res = Vi + ScaleByPow2(ratio, minExp);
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
}
