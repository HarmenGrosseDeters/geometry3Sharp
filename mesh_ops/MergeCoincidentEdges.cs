// Copyright (c) Ryan Schmidt (rms@gradientspace.com) - All Rights Reserved
// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using g3;

namespace gs
{
	/// <summary>
	/// Close cracks by merging coincident boundary edges, in place: pairs of boundary edges whose endpoints
	/// lie within MergeDistance of each other are welded (DMesh3.MergeEdges), so the mesh becomes connected
	/// across the crack. Only boundary edges with finite endpoints are considered; merges that DMesh3.MergeEdges
	/// rejects (eg incompatible orientation or non-manifold topology) are skipped. When an edge has multiple
	/// candidates within MergeDistance, they are tried in deterministic order: closest total endpoint distance
	/// first, then smallest dihedral angle between the attached triangles (preferring smooth continuation over
	/// folds), then edge ID. Does not fill gaps wider than MergeDistance (use a hole filler) and does not merge
	/// isolated vertices. Used by MeshAutoRepair.
	/// </summary>
	public class MergeCoincidentEdges
	{
		public DMesh3 Mesh;

		/// <summary>
		/// maximum distance between corresponding endpoints of edges to merge (inclusive; 0 merges exact
		/// coincident edges). A finite non-negative value is an absolute distance. NaN (default): relative to
		/// the mesh, MathUtil.ZeroTolerancef times the diagonal of the bounds of its triangles (the 1.0.324
		/// value 1e-6 for a mesh of diagonal 1); see EffectiveMergeDistance
		/// </summary>
		public double MergeDistance = double.NaN;

		/// <summary> the merge distance the last Apply() used (model units) </summary>
		public double EffectiveMergeDistance { get; private set; }

        /// <summary>
        /// if true, only merge edges that have exactly one candidate partner, which in turn has only them
        /// (the unambiguous cases)
        /// </summary>
        public bool OnlyUniquePairs = false;

		public MergeCoincidentEdges(DMesh3 mesh)
		{
			Mesh = mesh;
		}

		const double DistanceTieFraction = 1e-9;
		const double AngleTieRadians = 1e-9;

		struct EdgePair
		{
			public int EidA;
			public int EidB;
			public long DistKey;
			public long AngleKey;
		}

		/// <summary>
		/// Merge coincident boundary edges. Returns false if Mesh is null or MergeDistance is negative or infinite;
		/// otherwise true (check Mesh.IsClosed() for whether all boundaries closed).
		/// </summary>
		public virtual bool Apply()
		{
			EffectiveMergeDistance = double.NaN;
			if (Mesh == null)
				return false;

			double mergeDist = double.IsNaN(this.MergeDistance)
				? MeshScaleTolerance.Relative(Mesh, MathUtil.ZeroTolerancef) : this.MergeDistance;
			if (mergeDist < 0 || double.IsNaN(mergeDist) || double.IsInfinity(mergeDist))
				return false;
			EffectiveMergeDistance = mergeDist;

			// collect finite boundary edges in deterministic ascending edge-ID order
			List<int> bdryEdges = new List<int>();
			List<Vector3d> rawA = new List<Vector3d>();
			List<Vector3d> rawB = new List<Vector3d>();
			AxisAlignedBox3d bounds = AxisAlignedBox3d.Empty;
			foreach (int eid in Mesh.BoundaryEdgeIndices()) {
				Vector3d ea = Vector3d.Zero, eb = Vector3d.Zero;
				Mesh.GetEdgeV(eid, ref ea, ref eb);
				if (ea.IsFinite == false || eb.IsFinite == false)
					continue;
				bdryEdges.Add(eid);
				rawA.Add(ea);
				rawB.Add(eb);
				bounds.Contain(ea);
				bounds.Contain(eb);
			}
			int count = bdryEdges.Count;
			if (count < 2)
				return true;

			// shift and rescale by an exact power of two ONLY for spatial grid bucketing (endpoint distances
			// are measured on the raw coordinates below so a far outlier never rounds away crack gaps)
			Vector3d origin = bounds.Min;
			double maxDim = bounds.MaxDim;
			double invScale;
			if (double.IsInfinity(maxDim) || double.IsNaN(maxDim)) {
				origin = Vector3d.Zero;
				double maxAbs = Math.Max(bounds.Min.MaxAbs, bounds.Max.MaxAbs);
				invScale = maxAbs > 0 ? Pow2Inv(maxAbs) : 1.0;
				maxDim = double.PositiveInfinity;
			} else {
				invScale = maxDim > 0 ? Pow2Inv(maxDim) : 1.0;
			}

			double rScaled = mergeDist * invScale;
			double maxDimScaled = double.IsInfinity(maxDim) ? 4.0 : maxDim * invScale;
			int hashN = 64;
			if (Mesh.TriangleCount > 100000) hashN = 128;
			if (Mesh.TriangleCount > 1000000) hashN = 256;
			double cellSize;
			if (rScaled >= maxDimScaled || double.IsInfinity(rScaled)) {
				// every shifted/scaled midpoint lies within [0, maxDimScaled]^3 (or (-4, 4)^3 when maxDim overflows),
				// so checking the 27 neighbor cells covers every boundary edge
				cellSize = Math.Max(maxDimScaled * 2.0, 4.0);
			} else {
				cellSize = maxDimScaled / hashN;
				// cellSize must cover rScaled (with a small margin for midpoint rounding) so checking 27 cells is exact
				double minCell = rScaled > 0 ? rScaled * (1.0 + 1e-6) : 0;
				if (minCell > cellSize) cellSize = minCell;
				if (cellSize == 0 || double.IsInfinity(cellSize) || double.IsNaN(cellSize))
					cellSize = 1.0;
			}

			Vector3d[] normals = new Vector3d[count];
			Vector3i[] cells = new Vector3i[count];
			Dictionary<Vector3i, List<int>> grid = new Dictionary<Vector3i, List<int>>(count);
			for (int i = 0; i < count; ++i) {
				Vector3d pA = (rawA[i] - origin) * invScale;
				Vector3d pB = (rawB[i] - origin) * invScale;
				Vector3d mid = 0.5 * pA + 0.5 * pB;
				normals[i] = unit_tri_normal(Mesh, Mesh.GetEdgeT(bdryEdges[i]).a);
				Vector3i cell = to_cell(mid, cellSize);
				cells[i] = cell;
				List<int> bucket;
				if (grid.TryGetValue(cell, out bucket) == false) {
					bucket = new List<int>(4);
					grid[cell] = bucket;
				}
				bucket.Add(i);
			}

			// find all unique candidate pairs (i < j) within mergeDist on raw coordinates by checking 27 neighbor cells
			int[] candCount = new int[count];
			List<EdgePair> pairs = new List<EdgePair>();
			double refDist = mergeDist;
			if (double.IsInfinity(maxDim) == false && maxDim > 0 && refDist > 16.0 * maxDim)
				refDist = 16.0 * maxDim;
			double qScale = refDist > 0 ? Pow2Inv(refDist) : 0;
			double distQuantum = refDist > 0 ? DistanceTieFraction * (refDist * qScale) : 0;
			for (int i = 0; i < count; ++i) {
				Vector3i c0 = cells[i];
				for (int dz = -1; dz <= 1; ++dz) {
					for (int dy = -1; dy <= 1; ++dy) {
						for (int dx = -1; dx <= 1; ++dx) {
							List<int> bucket;
							if (grid.TryGetValue(new Vector3i(c0.x + dx, c0.y + dy, c0.z + dz), out bucket) == false)
								continue;
							for (int bi = 0; bi < bucket.Count; ++bi) {
								int j = bucket[bi];
								if (j <= i) continue;
								double pairDist;
								if (match_endpoints(rawA[i], rawB[i], rawA[j], rawB[j], mergeDist, out pairDist) == false)
									continue;
								candCount[i]++;
								candCount[j]++;
								double dihedral = normal_angle(normals[i], normals[j]);
								long distKey = 0;
								if (distQuantum > 0 && pairDist > 0) {
									double scaled = pairDist * qScale;
									double q = Math.Floor(scaled / distQuantum + 0.5);
									distKey = (q >= long.MaxValue) ? long.MaxValue : (long)q;
								}
								long angKey = (long)Math.Floor(dihedral / AngleTieRadians + 0.5);
								pairs.Add(new EdgePair {
									EidA = bdryEdges[i],
									EidB = bdryEdges[j],
									DistKey = distKey,
									AngleKey = angKey
								});
							}
						}
					}
				}
			}

			if (pairs.Count == 0)
				return true;

			if (OnlyUniquePairs) {
				Dictionary<int, int> toLocal = new Dictionary<int, int>(count);
				for (int i = 0; i < count; ++i)
					toLocal[bdryEdges[i]] = i;
				int write = 0;
				for (int k = 0; k < pairs.Count; ++k) {
					EdgePair p = pairs[k];
					if (candCount[toLocal[p.EidA]] == 1 && candCount[toLocal[p.EidB]] == 1)
						pairs[write++] = p;
				}
				pairs.RemoveRange(write, pairs.Count - write);
				if (pairs.Count == 0)
					return true;
			}

			// strict weak ordering: closest endpoints first, then smoothest dihedral, then deterministic edge IDs
			pairs.Sort((a, b) => {
				int cmp = a.DistKey.CompareTo(b.DistKey);
				if (cmp != 0) return cmp;
				cmp = a.AngleKey.CompareTo(b.AngleKey);
				if (cmp != 0) return cmp;
				cmp = a.EidA.CompareTo(b.EidA);
				if (cmp != 0) return cmp;
				return a.EidB.CompareTo(b.EidB);
			});

			for (int k = 0; k < pairs.Count; ++k) {
				int ea = pairs[k].EidA, eb = pairs[k].EidB;
				if (Mesh.IsEdge(ea) == false || Mesh.IsBoundaryEdge(ea) == false)
					continue;
				if (Mesh.IsEdge(eb) == false || Mesh.IsBoundaryEdge(eb) == false)
					continue;
				DMesh3.MergeEdgesInfo info;
				Mesh.MergeEdges(ea, eb, out info);
			}

			return true;
		}

		static Vector3i to_cell(Vector3d p, double cellSize)
		{
			return new Vector3i(
				(int)Math.Floor(p.x / cellSize),
				(int)Math.Floor(p.y / cellSize),
				(int)Math.Floor(p.z / cellSize));
		}

		static bool match_endpoints(Vector3d a, Vector3d b, Vector3d c, Vector3d d, double r, out double totalDist)
		{
			double dac, dbd = 0, dad, dbc = 0;
			bool direct = within(a, c, r, out dac) && within(b, d, r, out dbd);
			bool swapped = within(a, d, r, out dad) && within(b, c, r, out dbc);
			if (direct && swapped) {
				totalDist = Math.Min(dac + dbd, dad + dbc);
				return true;
			}
			if (direct) {
				totalDist = dac + dbd;
				return true;
			}
			if (swapped) {
				totalDist = dad + dbc;
				return true;
			}
			totalDist = double.PositiveInfinity;
			return false;
		}

		// scale-safe Euclidean distance <= r (works for r == 0 and avoids dx^2 overflow/underflow)
		static bool within(Vector3d u, Vector3d v, double r, out double dist)
		{
			double dx = Math.Abs(u.x - v.x);
			if (dx > r) { dist = double.PositiveInfinity; return false; }
			double dy = Math.Abs(u.y - v.y);
			if (dy > r) { dist = double.PositiveInfinity; return false; }
			double dz = Math.Abs(u.z - v.z);
			if (dz > r) { dist = double.PositiveInfinity; return false; }
			double m = Math.Max(dx, Math.Max(dy, dz));
			if (m == 0) { dist = 0; return true; }
			double s = Pow2Inv(m);
			double sx = dx * s, sy = dy * s, sz = dz * s;
			dist = Math.Sqrt(sx * sx + sy * sy + sz * sz) / s;
			return dist <= r;
		}

		// scale-safe Euclidean distance between finite points (avoids dx^2 overflow/underflow)
		internal static double SafeDistance(Vector3d u, Vector3d v)
		{
			double dx = Math.Abs(u.x - v.x);
			double dy = Math.Abs(u.y - v.y);
			double dz = Math.Abs(u.z - v.z);
			if (double.IsInfinity(dx) || double.IsInfinity(dy) || double.IsInfinity(dz)) {
				dx = Math.Abs(0.5 * u.x - 0.5 * v.x);
				dy = Math.Abs(0.5 * u.y - 0.5 * v.y);
				dz = Math.Abs(0.5 * u.z - 0.5 * v.z);
				double m2 = Math.Max(dx, Math.Max(dy, dz));
				if (m2 == 0) return 0;
				double s2 = Pow2Inv(m2);
				double sx2 = dx * s2, sy2 = dy * s2, sz2 = dz * s2;
				return 2.0 * (Math.Sqrt(sx2 * sx2 + sy2 * sy2 + sz2 * sz2) / s2);
			}
			double m = Math.Max(dx, Math.Max(dy, dz));
			if (m == 0) return 0;
			double s = Pow2Inv(m);
			double sx = dx * s, sy = dy * s, sz = dz * s;
			return Math.Sqrt(sx * sx + sy * sy + sz * sz) / s;
		}

		// exact power of two 2^(-floor(log2(x))) for finite x > 0 (netstandard2.0 has no Math.ScaleB / Math.ILogB)
		internal static double Pow2Inv(double x)
		{
			int shift = 0;
			if (x < 2.2250738585072014e-308) { x *= (1L << 54); shift = 54; }
			long bits = BitConverter.DoubleToInt64Bits(x);
			int exp = (int)((bits >> 52) & 0x7FF) - 1023 - shift;
			int target = -exp;
			if (target < -1022) target = -1022;
			if (target > 1023) target = 1023;
			return BitConverter.Int64BitsToDouble((long)(target + 1023) << 52);
		}

		// scale-safe unit normal of triangle (a, b, c); returns Zero if degenerate or non-finite
		internal static Vector3d SafeUnitNormal(Vector3d a, Vector3d b, Vector3d c)
		{
			Vector3d ab = b - a, ac = c - a;
			if (ab.IsFinite == false || ac.IsFinite == false)
				return Vector3d.Zero;
			double m = Math.Max(Math.Max(Math.Abs(ab.x), Math.Abs(ab.y)), Math.Max(Math.Abs(ab.z),
			           Math.Max(Math.Abs(ac.x), Math.Max(Math.Abs(ac.y), Math.Abs(ac.z)))));
			if (m == 0)
				return Vector3d.Zero;
			double s = Pow2Inv(m);
			Vector3d nn = (ab * s).Cross(ac * s);
			double nm = Math.Max(Math.Abs(nn.x), Math.Max(Math.Abs(nn.y), Math.Abs(nn.z)));
			if (nm == 0 || double.IsInfinity(nm) || double.IsNaN(nm))
				return Vector3d.Zero;
			nn *= Pow2Inv(nm);
			double len = nn.Length;
			return (len > 0 && MathUtil.IsFinite(len)) ? nn / len : Vector3d.Zero;
		}

		static Vector3d unit_tri_normal(DMesh3 mesh, int tid)
		{
			if (tid == DMesh3.InvalidID || mesh.IsTriangle(tid) == false)
				return Vector3d.Zero;
			Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
			mesh.GetTriVertices(tid, ref a, ref b, ref c);
			return SafeUnitNormal(a, b, c);
		}

		// angle in [0, pi] between unit normals; degenerate triangles get pi so well-formed pairs are preferred
		static double normal_angle(Vector3d a, Vector3d b)
		{
			double s = a.Cross(b).Length, c = a.Dot(b);
			if (s == 0 && c == 0)
				return Math.PI;
			return g3.CoreMathPort.CoreMath.Atan2(s, c);
		}
	}
}
