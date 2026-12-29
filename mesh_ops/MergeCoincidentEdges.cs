// Copyright (c) Ryan Schmidt (rms@gradientspace.com) - All Rights Reserved
// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using g3;

namespace gs
{
	/// <summary>
	/// Close cracks by merging coincident boundary edges, in place: pairs of boundary edges whose endpoints
	/// lie within |MergeDistance| of each other (strict &lt; for MergeDistance != 0; 0 merges exact coincident
	/// edges inclusively) are welded (DMesh3.MergeEdges), so the mesh becomes
	/// connected across the crack. Only boundary edges are considered; merges that DMesh3.MergeEdges rejects
	/// (eg because they would create non-manifold topology) are skipped.
	/// Unambiguous unique mutual pairs keep 1.0.324's exact priority-queue order. Within ambiguous clusters
	/// (3 or more mutually coincident edges, or edges with multiple candidates), pairs are tried in deterministic
	/// order: closest total endpoint distance first, then smallest dihedral angle between the attached triangles
	/// (preferring smooth continuation over folds), then edge ID; ambiguous clusters may therefore weld
	/// differently from 1.0.324 in general. Oversized clusters (&gt; 64 candidates per edge or &gt; 65 536 ranked
	/// pairs) fall back to 1.0.324's priority queue (matching 1.0.324 bit for bit when no ranked edges exist).
	/// Does not fill gaps wider than MergeDistance (use a hole filler) and does not merge isolated vertices.
	/// Used by MeshAutoRepair.
	/// </summary>
	public class MergeCoincidentEdges
	{
		public DMesh3 Mesh;

		/// <summary>
		/// maximum distance between corresponding endpoints of edges to merge (strict &lt; for non-zero values,
		/// acting on |MergeDistance|; 0 merges exact coincident edges inclusively). A finite value is an
		/// absolute distance. NaN (default): relative to the mesh, MathUtil.ZeroTolerancef times the diagonal
		/// of the bounds of its triangles (the 1.0.324 value 1e-6 for a mesh of diagonal 1); see
		/// EffectiveMergeDistance
		/// </summary>
		public double MergeDistance = double.NaN;

		/// <summary> the merge distance the last Apply() used (model units) </summary>
		public double EffectiveMergeDistance { get; private set; }

        /// <summary>
        /// if true, only merge edges that have exactly one candidate partner, which in turn has only them
        /// (the unambiguous cases)
        /// </summary>
        public bool OnlyUniquePairs = false;

		// also weld where neighbour triangles run opposite to each other (see DMesh3.MergeEdges); MeshAutoRepair sets it,
		// it re-orients the mesh afterwards
		internal bool AllowFlippedNeighbours;

		public MergeCoincidentEdges(DMesh3 mesh)
		{
			Mesh = mesh;
		}

		internal const int MaxRankedCandidatesPerEdge = 64;
		internal bool RefineSearch = true;	// (tests) false: the cells as wide as asked for; the same result, slower where one is crowded
		internal int SearchRefinements;		// (tests) how many times the cells of the search were made finer
		internal const int MaxRankedPairs = 65536;
		internal long LastRankedPairs { get; private set; }

		double merge_r2;

		const double DistanceTieFraction = 1e-9;
		const double AngleTieRadians = 1e-9;

		struct EdgePair
		{
			public int EidA;
			public int EidB;
			public long DistKey;
			public long AngleKey;
		}

		/// <summary> merge the coincident boundary edges; throws ArgumentNullException if Mesh is null, otherwise returns true (check Mesh.IsClosed() for the result) </summary>
		public virtual bool Apply() {
			LastRankedPairs = 0;
			if (Mesh == null) {
				EffectiveMergeDistance = double.NaN;
				throw new ArgumentNullException(nameof(Mesh));
			}

			double MergeDistance = double.IsNaN(this.MergeDistance)
				? MeshScaleTolerance.Relative(Mesh, MathUtil.ZeroTolerancef) : this.MergeDistance;
			EffectiveMergeDistance = MergeDistance;
			double absDist = Math.Abs(MergeDistance);
			merge_r2 = MergeDistance * MergeDistance;

			Vector3d a = Vector3d.Zero, b = Vector3d.Zero;
			Vector3d c = Vector3d.Zero, d = Vector3d.Zero;

			// find edge equivalence sets. First we find all other edges with same
			// midpoint, and then we check if endpoints are the same in second loop
			List<int>[] EquivSets = new List<int>[Mesh.MaxEdgeID];
			HashSet<int> remaining = new HashSet<int>();

			if (absDist == 0) {
				var exactMidpoints = new Dictionary<Vector3d, List<int>>();
				foreach (int eid in Mesh.BoundaryEdgeIndices()) {
					Vector3d midpt = Mesh.GetEdgePoint(eid, 0.5);
					if (midpt.IsFinite == false)
						continue;
					midpt = normalize_zero(midpt);
					List<int> bucket;
					if (exactMidpoints.TryGetValue(midpt, out bucket) == false) {
						bucket = new List<int>(2);
						exactMidpoints[midpt] = bucket;
					}
					bucket.Add(eid);
				}
				foreach (int eid in Mesh.BoundaryEdgeIndices()) {
					Vector3d midpt = Mesh.GetEdgePoint(eid, 0.5);
					if (midpt.IsFinite == false)
						continue;
					List<int> bucket;
					if (exactMidpoints.TryGetValue(normalize_zero(midpt), out bucket) == false || bucket.Count <= 1)
						continue;
					Mesh.GetEdgeV(eid, ref a, ref b);
					List<int> equiv = new List<int>(bucket.Count - 1);
					for (int i = 0; i < bucket.Count; ++i) {
						int other = bucket[i];
						if (other != eid) {
							Mesh.GetEdgeV(other, ref c, ref d);
							if ((a == c && b == d) || (a == d && b == c))
								equiv.Add(other);
						}
					}
					if (equiv.Count > 0) {
						EquivSets[eid] = equiv;
						remaining.Add(eid);
					}
				}
			} else {
				// construct hash table for edge midpoints
				MeshBoundaryEdgeMidpoints pointset = new MeshBoundaryEdgeMidpoints(this.Mesh);
				PointSetHashtable hash = new PointSetHashtable(pointset);
				int hashN = 64;
				if (Mesh.TriangleCount > 100000)   hashN = 128;
				if (Mesh.TriangleCount > 1000000)  hashN = 256;
				// FindInBall needs cells at least |MergeDistance| wide: when the boundary is one short crack, the
				// midpoints span far less than hashN * |MergeDistance|
				AxisAlignedBox3d bounds = BoundsUtil.Bounds(pointset);
				double cellSize = bounds.MaxDim / hashN;
				if (absDist > cellSize) cellSize = absDist;
				if (RefineSearch)
					hash.BuildForBalls(cellSize, bounds.Min, absDist);
				else
					hash.Build(cellSize, bounds.Min);
				SearchRefinements = hash.Refinements;

				int[] buffer = new int[1024];
				foreach ( int eid in Mesh.BoundaryEdgeIndices() ) {
					Vector3d midpt = Mesh.GetEdgePoint(eid, 0.5);
					int N;
					while (hash.FindInBallInOrder(midpt, absDist, buffer, out N) == false)
						buffer = new int[2 * buffer.Length];        // too many points for the buffer: grow it
					if (N == 1 && buffer[0] != eid)
						throw new Exception("MergeCoincidentEdges.Apply: how could this happen?!");
					if (N <= 1)
						continue;  // unique edge

					Mesh.GetEdgeV(eid, ref a, ref b);

					// if same endpoints, add to equivalence set
					List<int> equiv = new List<int>(N - 1);
					for (int i = 0; i < N; ++i) {
						if (buffer[i] != eid) {
							Mesh.GetEdgeV(buffer[i], ref c, ref d);
							if ( is_same_edge(ref a, ref b, ref c, ref d))
								equiv.Add(buffer[i]);
						}
					}
					if (equiv.Count > 0) {
						EquivSets[eid] = equiv;
						remaining.Add(eid);
					}
				}
			}

			// Enqueue all remaining edges in master's exact order and priority (except OnlyUniquePairs,
			// which matches master's filtered queue). The unstable heap therefore dequeues unique mutual
			// pairs in master's exact order even when ambiguous clusters exist elsewhere in the mesh.
			bool[] isUniqueMutual = new bool[Mesh.MaxEdgeID];
			List<int> ranked = OnlyUniquePairs ? null : new List<int>();
			List<int> fallback = OnlyUniquePairs ? null : new List<int>();
			DynamicPriorityQueue<DuplicateEdge> Q = new DynamicPriorityQueue<DuplicateEdge>();
			foreach ( int i in remaining ) {
				bool mutual = false;
				if (EquivSets[i].Count == 1) {
					int j = EquivSets[i][0];
					if (EquivSets[j] != null && EquivSets[j].Count == 1 && EquivSets[j][0] == i)
						mutual = true;
				}
				if (mutual) {
					isUniqueMutual[i] = true;
					Q.Enqueue(new DuplicateEdge() { eid = i }, 1);
				} else if (OnlyUniquePairs == false) {
					Q.Enqueue(new DuplicateEdge() { eid = i }, EquivSets[i].Count);
					if (EquivSets[i].Count <= MaxRankedCandidatesPerEdge)
						ranked.Add(i);
					else
						fallback.Add(i);
				}
			}

			// When nothing is ranked and an oversized cluster falls back, master's single queue runs to completion.
			bool runAllInMasterQueue = (ranked != null && ranked.Count == 0 && fallback.Count > 0);
			drain_queue(Q, EquivSets, remaining, runAllInMasterQueue ? null : isUniqueMutual);
			if (runAllInMasterQueue)
				return true;

			if (ranked != null && ranked.Count > 0)
				merge_ambiguous_ranked(ranked, EquivSets, remaining, absDist, fallback);

			if (fallback != null && fallback.Count > 0)
				merge_ambiguous_queue(fallback, EquivSets, remaining);

			return true;
		}

		void merge_ambiguous_ranked(List<int> ranked, List<int>[] equivSets, HashSet<int> remaining, double absDist, List<int> fallback)
		{
			Dictionary<int, Vector3d> normals = new Dictionary<int, Vector3d>(ranked.Count);
			for (int i = 0; i < ranked.Count; ++i) {
				int eid = ranked[i];
				normals[eid] = unit_tri_normal(Mesh, Mesh.GetEdgeT(eid).a);
			}

			double distQuantum = (absDist > 0 && MathUtil.IsFinite(absDist)) ? DistanceTieFraction * absDist : 0;
			HashSet<long> seen = new HashSet<long>(EdgeKeyComparer.Instance);
			List<EdgePair> pairs = new List<EdgePair>();
			Vector3d a = Vector3d.Zero, b = Vector3d.Zero;
			Vector3d c = Vector3d.Zero, d = Vector3d.Zero;
			for (int i = 0; i < ranked.Count; ++i) {
				int ea = ranked[i];
				List<int> equiv = equivSets[ea];
				if (equiv == null)
					continue;
				if (pairs.Count >= MaxRankedPairs) {
					fallback.Add(ea);
					continue;
				}
				Mesh.GetEdgeV(ea, ref a, ref b);
				Vector3d na = normals[ea];
				for (int k = 0; k < equiv.Count; ++k) {
					int eb = equiv[k];
					if (equivSets[eb] == null || equivSets[eb].Count > MaxRankedCandidatesPerEdge)
						continue;
					int lo = (ea < eb) ? ea : eb;
					int hi = (ea < eb) ? eb : ea;
					long pairKey = ((long)lo << 32) | (uint)hi;
					if (seen.Add(pairKey) == false)
						continue;
					if (pairs.Count >= MaxRankedPairs) {
						fallback.Add(ea);
						break;
					}
					Mesh.GetEdgeV(eb, ref c, ref d);
					double pairDist = matched_endpoint_distance(ref a, ref b, ref c, ref d);
					Vector3d nb = normals[eb];
					double dihedral = normal_angle(na, nb);
					long distKey = 0;
					if (distQuantum > 0 && pairDist > 0) {
						double q = Math.Floor(pairDist / distQuantum + 0.5);
						distKey = (q >= long.MaxValue) ? long.MaxValue : (long)q;
					}
					long angKey = (long)Math.Floor(dihedral / AngleTieRadians + 0.5);
					pairs.Add(new EdgePair {
						EidA = lo,
						EidB = hi,
						DistKey = distKey,
						AngleKey = angKey
					});
				}
			}

			LastRankedPairs = pairs.Count;

			// strict weak ordering: closest endpoints first, then smoothest dihedral, then deterministic edge IDs
			pairs.Sort((p, q) => {
				int cmp = p.DistKey.CompareTo(q.DistKey);
				if (cmp != 0) return cmp;
				cmp = p.AngleKey.CompareTo(q.AngleKey);
				if (cmp != 0) return cmp;
				cmp = p.EidA.CompareTo(q.EidA);
				if (cmp != 0) return cmp;
				return p.EidB.CompareTo(q.EidB);
			});

			for (int k = 0; k < pairs.Count; ++k) {
				int ea = pairs[k].EidA, eb = pairs[k].EidB;
				if (Mesh.IsEdge(ea) == false || Mesh.IsBoundaryEdge(ea) == false)
					continue;
				if (Mesh.IsEdge(eb) == false || Mesh.IsBoundaryEdge(eb) == false)
					continue;
				DMesh3.MergeEdgesInfo info;
				if (Mesh.MergeEdges(ea, eb, out info, AllowFlippedNeighbours) == MeshResult.Ok) {
					equivSets[ea] = null;
					equivSets[eb] = null;
					remaining.Remove(ea);
					remaining.Remove(eb);
				}
			}
		}

		void merge_ambiguous_queue(IEnumerable<int> edges, List<int>[] equivSets, HashSet<int> remaining)
		{
			DynamicPriorityQueue<DuplicateEdge> Q = new DynamicPriorityQueue<DuplicateEdge>();
			foreach (int eid in edges) {
				if (equivSets[eid] != null && remaining.Contains(eid))
					Q.Enqueue(new DuplicateEdge() { eid = eid }, equivSets[eid].Count);
			}
			drain_queue(Q, equivSets, remaining, null);
		}

		void drain_queue(DynamicPriorityQueue<DuplicateEdge> Q, List<int>[] equivSets, HashSet<int> remaining, bool[] onlyProcess)
		{
			while (Q.Count > 0) {
				DuplicateEdge e = Q.Dequeue();
				if (onlyProcess != null && onlyProcess[e.eid] == false)
					continue;
				if (Mesh.IsEdge(e.eid) == false || equivSets[e.eid] == null || remaining.Contains(e.eid) == false)
					continue;
				if (Mesh.IsBoundaryEdge(e.eid) == false)
					continue;

				List<int> equiv = equivSets[e.eid];
				for (int i = 0; i < equiv.Count; ++i) {
					int other_eid = equiv[i];
					if (Mesh.IsEdge(other_eid) == false || Mesh.IsBoundaryEdge(other_eid) == false)
						continue;

					DMesh3.MergeEdgesInfo info;
					if (Mesh.MergeEdges(e.eid, other_eid, out info, AllowFlippedNeighbours) != MeshResult.Ok) {
						equiv.RemoveAt(i);
						i--;
						if (equivSets[other_eid] != null)
							equivSets[other_eid].Remove(e.eid);
					} else {
						equivSets[other_eid] = null;
						remaining.Remove(other_eid);
						break;
					}
				}
				equivSets[e.eid] = null;
				remaining.Remove(e.eid);
			}
		}

		static Vector3d normalize_zero(Vector3d v)
		{
			return new Vector3d(v.x + 0.0, v.y + 0.0, v.z + 0.0);
		}

		double matched_endpoint_distance(ref Vector3d a, ref Vector3d b, ref Vector3d c, ref Vector3d d)
		{
			double dac2 = a.DistanceSquared(c), dbd2 = b.DistanceSquared(d);
			double dad2 = a.DistanceSquared(d), dbc2 = b.DistanceSquared(c);
			bool direct = dac2 <= merge_r2 && dbd2 <= merge_r2;
			bool swapped = dad2 <= merge_r2 && dbc2 <= merge_r2;
			if (direct && swapped)
				return Math.Min(Math.Sqrt(dac2) + Math.Sqrt(dbd2), Math.Sqrt(dad2) + Math.Sqrt(dbc2));
			if (direct)
				return Math.Sqrt(dac2) + Math.Sqrt(dbd2);
			return Math.Sqrt(dad2) + Math.Sqrt(dbc2);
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
			Vector3d nn = (ab / m).Cross(ac / m);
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

		bool is_same_edge(ref Vector3d a, ref Vector3d b, ref Vector3d c, ref Vector3d d) {
			return (a.DistanceSquared(c) < merge_r2 && b.DistanceSquared(d) < merge_r2) ||
				(a.DistanceSquared(d) < merge_r2 && b.DistanceSquared(c) < merge_r2);
		}

		class DuplicateEdge : DynamicPriorityQueueNode {
			public int eid;
		}
    }
}
