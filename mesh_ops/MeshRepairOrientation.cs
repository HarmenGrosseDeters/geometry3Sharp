// Copyright (c) Ryan Schmidt (rms@gradientspace.com) - All Rights Reserved
// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using g3;

namespace gs
{
	/// <summary>
	/// Repairs triangle orientation in place. OrientComponents() makes the orientation consistent within
	/// each edge-connected component (patches of consistent triangles flipped along a spanning tree, see there;
	/// KeepShortSeams = false: flood fill from an arbitrary triangle, reversing neighbours that disagree, as
	/// geometry3Sharp 1.0.324); SolveGlobalOrientation() then reverses whole components that face inwards, judged by ray
	/// casts from far outside (the side of the triangles that is visible from outside should be the front).
	///
	/// Call OrientComponents() first: SolveGlobalOrientation() works on the components it found.
	/// Non-orientable components (eg Moebius strips) keep a seam of inconsistent orientation. The global step
	/// is a heuristic for open or nested surfaces; for closed meshes MeshPostRepairCleanup.FindInvertedComponents
	/// (signed volume and nesting) is an alternative. Used by MeshAutoRepair.
	/// </summary>
	public class MeshRepairOrientation
	{
		/// <summary> the mesh whose triangles are reoriented in place </summary>
		public DMesh3 Mesh;

		DMeshAABBTree3 spatial;
		protected DMeshAABBTree3 Spatial {
			get {
				// (a tree of another mesh, or from before a change of this one, eg by turning triangles, is not used)
				if (spatial == null || spatial.Mesh != Mesh || spatial.IsValid == false)
					spatial = new DMeshAABBTree3(Mesh, true);
				return spatial; 
			}
		}

		/// <summary>
		/// OrientComponents keeps consistently oriented patches together and leaves a short seam in non-orientable
		/// components (default). false: the depth-first propagation of geometry3Sharp 1.0.324.
		/// </summary>
		public bool KeepShortSeams = true;

		/// <summary>
		/// ComputeStatistics skips triangles with area below DegenerateAreaFactor * diag^2 (diagonal of the bounds of
		/// the triangles): their normals give no evidence. Relative, so the result does not depend on the model units;
		/// 1e-10 equals the absolute 1e-6 of geometry3Sharp 1.0.324 for a model of diagonal 100.
		/// </summary>
		internal double DegenerateAreaFactor = 1e-10;

		/// <summary>
		/// The rays of ComputeStatistics go through a tree that holds long oblique triangles as several boxes: the same hits, the same
		/// result, bit for bit, but the rays of a mesh with many long oblique triangles (a CAD model with long thin strips, rotated off the
		/// axes) pay for their big boxes in the plain tree (20 to 43 s for 1.4M rays on 718k triangles). null (default): used where at
		/// least 200 triangles and one per thousand of the component have a box of at least 100 times their area (decided per component); true: always; false: never (the plain tree).
		/// </summary>
		internal bool? SplitLongTriangles = null;

		internal int rayTreeComponents;     // (components of ComputeStatistics that used the ray tree of long triangles; for tests)

		/// <summary> the sums (inFacing, outFacing) of each component of the last ComputeStatistics, for tests </summary>
		internal double[][] ComponentEvidenceForTests()
		{
			var r = new double[Components.Count][];
			for (int i = 0; i < r.Length; ++i) r[i] = new[] { Components[i].inFacing, Components[i].outFacing };
			return r;
		}

		/// <summary> spatial is an optional prebuilt AABB tree of mesh3 (built on demand otherwise, or when the mesh has changed since) </summary>
		public MeshRepairOrientation(DMesh3 mesh3, DMeshAABBTree3 spatial = null)
		{
			Mesh = mesh3;
			this.spatial = spatial;
		}


		class Component
		{
			public List<int> triangles;
			public double outFacing;
			public double inFacing;
		}
		List<Component> Components = new List<Component>();
		DMesh3 componentsOf;        // the mesh of Components and its ShapeTimestamp then: they say nothing about another mesh or a changed one
		int componentsStamp;
		internal int partSearches;          // (how often OrientComponents ran; for tests)




		// TODO:
		//  - (in merge coincident) don't merge tris with same/opposite normals (option)
		//  - after orienting components, try to find adjacent open components and
		//    transfer orientation between them
		//  - orient via nesting


		/// <summary>
		/// Make the orientation consistent within each connected component (triangles connected by edges).
		/// Patches of triangles that are already consistently oriented with each other are kept together
		/// and flipped as a whole: along a maximum spanning tree of the patch adjacency (weight = number of
		/// shared edges), each patch is oriented against its parent, starting from the largest patch, which
		/// keeps its orientation. An orientable component ends up consistent. A non-orientable one (or one
		/// whose patches cannot be 2-coloured) keeps the inconsistent edges between patches off the tree,
		/// which are few, where a depth-first propagation from a single triangle could leave a long seam
		/// anywhere in it. Whether that is the outward orientation is decided by SolveGlobalOrientation.
		/// With KeepShortSeams = false, the depth-first propagation of geometry3Sharp 1.0.324 is used instead.
		/// </summary>
		public void OrientComponents()
		{
			if (KeepShortSeams)
				orient_patches();
			else
				orient_depth_first();
			componentsOf = Mesh; componentsStamp = Mesh.ShapeTimestamp;
			++partSearches;
		}

		void orient_patches()
		{
			Components = new List<Component>();

			// patches: union over consistently oriented interior edges
			int maxT = Mesh.MaxTriangleID;
			int[] patch = new int[maxT];
			for (int i = 0; i < maxT; ++i)
				patch[i] = i;
			var seamEdges = new List<int>();
			foreach (int eid in Mesh.EdgeIndices()) {
				Index2i et = Mesh.GetEdgeT(eid);
				if (et.b == DMesh3.InvalidID)
					continue;
				if (is_consistent(eid, et))
					union(patch, et.a, et.b);
				else
					seamEdges.Add(eid);
			}

			// patch adjacency (all edges between two different patches are inconsistent), heaviest first
			var weight = new Dictionary<long, int>(MixedKeyComparer.Instance);
			foreach (int eid in seamEdges) {
				Index2i et = Mesh.GetEdgeT(eid);
				int pa = find(patch, et.a), pb = find(patch, et.b);
				if (pa == pb)
					continue;
				long key = ((long)Math.Min(pa, pb) << 32) | (uint)Math.Max(pa, pb);
				int w;
				weight.TryGetValue(key, out w);
				weight[key] = w + 1;
			}
			var pairs = weight.ToList();
			pairs.Sort((x, y) => (x.Value != y.Value) ? y.Value.CompareTo(x.Value) : x.Key.CompareTo(y.Key));

			// maximum spanning forest of the patches (Kruskal)
			int[] tree = new int[maxT];
			for (int i = 0; i < maxT; ++i)
				tree[i] = i;
			var adj = new Dictionary<int, List<int>>();
			foreach (var kv in pairs) {
				int pa = (int)(kv.Key >> 32), pb = (int)(kv.Key & 0xffffffff);
				if (find(tree, pa) == find(tree, pb))
					continue;
				union(tree, pa, pb);
				add_adj(adj, pa, pb);
				add_adj(adj, pb, pa);
			}

			// triangles and area per patch
			var patchTris = new Dictionary<int, List<int>>();
			var patchArea = new Dictionary<int, double>();
			foreach (int tid in Mesh.TriangleIndices()) {
				int p = find(patch, tid);
				List<int> list;
				if (patchTris.TryGetValue(p, out list) == false) {
					patchTris[p] = list = new List<int>();
					patchArea[p] = 0;
				}
				list.Add(tid);
				patchArea[p] += Mesh.GetTriArea(tid);
			}

			// per tree (= connected component): start at its largest patch, flip every other level
			var byTree = new Dictionary<int, List<int>>();
			foreach (int p in patchTris.Keys) {
				int r = find(tree, p);
				List<int> list;
				if (byTree.TryGetValue(r, out list) == false)
					byTree[r] = list = new List<int>();
				list.Add(p);
			}
			var flip = new Dictionary<int, bool>();
			var queue = new Queue<int>();
			foreach (List<int> ps in byTree.Values) {
				int root = ps[0];
				foreach (int p in ps)
					if (patchArea[p] > patchArea[root] || (patchArea[p] == patchArea[root] && patchTris[p].Count > patchTris[root].Count))
						root = p;
				flip[root] = false;
				queue.Enqueue(root);
				Component c = new Component() { triangles = new List<int>() };
				while (queue.Count > 0) {
					int p = queue.Dequeue();
					bool f = flip[p];
					foreach (int tid in patchTris[p]) {
						if (f)
							Mesh.ReverseTriOrientation(tid);
						c.triangles.Add(tid);
					}
					List<int> nbrs;
					if (adj.TryGetValue(p, out nbrs) == false)
						continue;
					foreach (int q in nbrs) {
						if (flip.ContainsKey(q))
							continue;
						flip[q] = !f;
						queue.Enqueue(q);
					}
				}
				Components.Add(c);
			}

			smooth_seams();
		}

		/// <summary>
		/// A triangle with two or three inconsistent edges is flipped (fewer inconsistent edges), until
		/// there is none: straightens jagged seams.
		/// </summary>
		void smooth_seams()
		{
			var queue = new Queue<int>(Mesh.TriangleIndices());
			int maxFlips = 10 * Mesh.TriangleCount;
			while (queue.Count > 0 && maxFlips > 0) {
				int tid = queue.Dequeue();
				if (Mesh.IsTriangle(tid) == false)
					continue;
				Index3i te = Mesh.GetTriEdges(tid);
				int bad = 0;
				for (int j = 0; j < 3; ++j) {
					Index2i et = Mesh.GetEdgeT(te[j]);
					if (et.b != DMesh3.InvalidID && is_consistent(te[j], et) == false)
						bad++;
				}
				if (bad < 2)
					continue;
				Mesh.ReverseTriOrientation(tid);
				maxFlips--;
				Index3i nbrs = Mesh.GetTriNeighbourTris(tid);
				for (int j = 0; j < 3; ++j)
					if (nbrs[j] != DMesh3.InvalidID)
						queue.Enqueue(nbrs[j]);
			}
		}

		// geometry3Sharp 1.0.324: each triangle oriented like the one it is reached from, depth-first
		void orient_depth_first()
		{
			Components = new List<Component>();

			HashSet<int> remaining = new HashSet<int>(Mesh.TriangleIndices());
			List<int> stack = new List<int>();
			while (remaining.Count > 0) {
				Component c = new Component();
				c.triangles = new List<int>();

				stack.Clear();
				int start = remaining.First();
				remaining.Remove(start);
				c.triangles.Add(start);
				stack.Add(start);
				while (stack.Count > 0) {
					int cur = stack[stack.Count - 1];
					stack.RemoveAt(stack.Count - 1);
					Index3i tcur = Mesh.GetTriangle(cur);

					Index3i nbrs = Mesh.GetTriNeighbourTris(cur);
					for (int j = 0; j < 3; ++j) {
						int nbr = nbrs[j];
						if (remaining.Contains(nbr) == false)
							continue;

						int a = tcur[j];
						int b = tcur[(j+1)%3];

						Index3i tnbr = Mesh.GetTriangle(nbr);
						if (IndexUtil.find_tri_ordered_edge(b, a, ref tnbr) == DMesh3.InvalidID) {
							Mesh.ReverseTriOrientation(nbr);
						}
						stack.Add(nbr);
						remaining.Remove(nbr);
						c.triangles.Add(nbr);
					}

				}

				Components.Add(c);
			}
		}

		bool is_consistent(int eid, Index2i et)
		{
			Index2i ev = Mesh.GetEdgeV(eid);
			Index3i ta = Mesh.GetTriangle(et.a), tb = Mesh.GetTriangle(et.b);
			return (IndexUtil.find_tri_ordered_edge(ev.a, ev.b, ref ta) != DMesh3.InvalidID)
				!= (IndexUtil.find_tri_ordered_edge(ev.a, ev.b, ref tb) != DMesh3.InvalidID);
		}

		// patch ids of neighbours are close, and long.GetHashCode (low ^ high word) maps such pairs to few buckets
		class MixedKeyComparer : IEqualityComparer<long>
		{
			public static readonly MixedKeyComparer Instance = new MixedKeyComparer();
			public bool Equals(long x, long y) { return x == y; }
			public int GetHashCode(long k) { return (int)(((ulong)k * 0x9E3779B97F4A7C15UL) >> 32); }
		}

		static int find(int[] parent, int x)
		{
			while (parent[x] != x) {
				parent[x] = parent[parent[x]];
				x = parent[x];
			}
			return x;
		}
		static void union(int[] parent, int a, int b)
		{
			int ra = find(parent, a), rb = find(parent, b);
			if (ra != rb)
				parent[Math.Max(ra, rb)] = Math.Min(ra, rb);
		}
		static void add_adj(Dictionary<int, List<int>> adj, int a, int b)
		{
			List<int> list;
			if (adj.TryGetValue(a, out list) == false)
				adj[a] = list = new List<int>();
			list.Add(b);
		}





		/// <summary>
		/// For each component found by OrientComponents(), sum the area of triangles hit from the front and
		/// from the back by rays from far outside (used by SolveGlobalOrientation). If Mesh was changed or set to another
		/// mesh since OrientComponents(), that is called again first.
		/// </summary>
		public void ComputeStatistics()
		{
			compute_statistics(false);
		}
		// stopWhenCertain: a component's sums can end as soon as no triangle left could change which one is larger
		void compute_statistics(bool stopWhenCertain)
		{
			if (componentsOf != null && (componentsOf != Mesh || componentsStamp != Mesh.ShapeTimestamp))
				OrientComponents();
			if (Components.Count <= 1)
				{ var s = this.Spatial; }  // make sure this exists (one component: its rays go through the tree of the mesh; else through a tree of the component, below)
            // (bounds of the finite triangles: one non-finite vertex made them infinite or NaN, so every triangle was
            // skipped as degenerate and the far ray origins were not finite, ie no evidence at all)
            finiteBounds = finite_triangle_bounds(Mesh.TriangleIndices());
            areaDiag = Mesh.TriangleCount > 0 ? finiteBounds.DiagonalLength : 0;
            // Cannot do in parallel because we set a filter on spatial DS. 
            // Also we are doing rays in parallel anyway...
            foreach ( var c in Components ) {
                compute_statistics(c, stopWhenCertain);
            }
		}
		/// <summary> (tests, benchmarks) SolveGlobalOrientation asks every triangle, as ComputeStatistics </summary>
		internal bool FullSumsForTests;
		/// <summary> (tests) smaller components are asked whole </summary>
		internal int MinTrianglesOfRounds = 4096;
		/// <summary> (tests) triangles that the rays were shot for, or found without evidence before </summary>
		internal long RaysAskedFor;

		// the shares of the area after which the sums are looked at. (No answer can be certain before half of the area is asked)
		static readonly double[] RoundShares = { 0.52, 0.56, 0.6, 0.65, 0.7, 0.75, 0.8, 0.85, 0.9, 0.95 };
		// Which sum is larger is certain if the lead is more than the area of the triangles not asked yet: each adds its area to one sum or to none. All sums here are of numbers of at least 0, and of fewer
		// than 2^30 of them, so in any order each is within a share of 2^30 * 2^-53 = 1.2e-7 of the exact sum, those of the full comparison too: Margin covers them all
		const double Margin = 1e-6;
		internal static bool is_certain(double lead, double other, double rest) { return lead * (1 - Margin) > (other + rest) * (1 + Margin); }

		// Asks the triangles in rounds, large ones first, inside a round in the order of the tree (rays that lie side by side read the same boxes). True with the sums so far in c as soon as it is certain
		// which one is larger; false if that never was: then every triangle has been asked
		bool sum_in_rounds(Component c, double[] areas, sbyte[] evidence, Action<int> look, DMeshAABBTree3 tree, bool own)
		{
			int n = areas.Length;
			double total = 0;
			foreach (double a in areas) total += a;
			bool stops = n < (1 << 30) && total > 1e-290 && total < 1e300;		// (else the margin says nothing: numbers without all their digits, or overflow)

			int[] inTree = new int[n];
			int at = 0;
			// (a tree that the mesh has left behind is not asked here: the rays report it, if there is one to shoot)
			if (tree == null || tree.IsValid == false) {
				for (int i = 0; i < n; ++i) inTree[i] = i;
			} else {
				int[] indexOf = null;
				var seen = new bool[n];
				if (own == false) {
					indexOf = new int[Mesh.MaxTriangleID];
					for (int i = 0; i < indexOf.Length; ++i) indexOf[i] = -1;
					for (int i = 0; i < n; ++i) indexOf[c.triangles[i]] = i;
				}
				tree.DoTraversal(new DMeshAABBTree3.TreeTraversal() { NextTriangleF = (t) => {
					int i = own ? t : indexOf[t];
					if (i >= 0) { seen[i] = true; inTree[at++] = i; }
				} });
				// (the tree leaves out triangles with a corner that is not finite: they give no evidence)
				for (int i = 0; i < n; ++i)
					if (seen[i] == false) inTree[at++] = i;
			}

			// by size, in steps of 1/8 of a power of two (the upper bits of the number), the largest first; then cut into the rounds
			const int shift = 49, sizes = 1 << 14;
			int[] start = new int[sizes + 1];
			foreach (double a in areas) start[sizes - (int)(BitConverter.DoubleToInt64Bits(a) >> shift)]++;
			for (int k = 1; k <= sizes; ++k) start[k] += start[k - 1];
			int[] bySize = new int[n];
			for (int k = n - 1; k >= 0; --k)
				bySize[--start[sizes - (int)(BitConverter.DoubleToInt64Bits(areas[inTree[k]]) >> shift)]] = inTree[k];
			int rounds = stops ? RoundShares.Length + 1 : 1;
			byte[] roundOf = new byte[n];
			double[] areaOf = new double[rounds];
			int[] end = new int[rounds];
			double sum = 0;
			int round = 0;
			foreach (int i in bySize) {
				while (round < rounds - 1 && sum >= RoundShares[round] * total) round++;
				roundOf[i] = (byte)round;
				areaOf[round] += areas[i];
				end[round]++;
				sum += areas[i];
			}
			for (int k = 1; k < rounds; ++k) end[k] += end[k - 1];
			int[] order = bySize;
			int[] next = new int[rounds];
			for (int k = 1; k < rounds; ++k) next[k] = end[k - 1];
			foreach (int i in inTree) order[next[roundOf[i]]++] = i;

			for (int k = 0, first = 0; k < rounds; first = end[k++]) {
				if (end[k] > first)
					gParallel.BlockStartEnd(first, end[k] - 1, (a, b) => {
						for (int j = a; j <= b; ++j)
							look(order[j]);
					});
				if (k == rounds - 1)
					break;
				for (int j = first; j < end[k]; ++j) {
					int i = order[j];
					if (evidence[i] < 0)
						c.inFacing += areas[i];
					else if (evidence[i] > 0)
						c.outFacing += areas[i];
				}
				double rest = 0;
				for (int l = k + 1; l < rounds; ++l) rest += areaOf[l];
				if (is_certain(c.inFacing, c.outFacing, rest) || is_certain(c.outFacing, c.inFacing, rest)) {
					RaysAskedFor += end[k];
					return true;
				}
			}
			return false;
		}

		/// <summary> (tests) the sums of the rounds for triangles of these areas that give the evidence answers (1 front, -1 back, 0 none); false: never certain, so all were asked </summary>
		internal bool SumsInRoundsForTests(double[] areas, sbyte[] answers, out double inFacing, out double outFacing)
		{
			var c = new Component();
			var evidence = new sbyte[areas.Length];
			bool certain = sum_in_rounds(c, areas, evidence, i => { evidence[i] = answers[i]; }, null, true);
			if (certain == false && evidence.SequenceEqual(answers) == false)
				throw new InvalidOperationException("not every triangle was asked");
			inFacing = c.inFacing;
			outFacing = c.outFacing;
			return certain;
		}

		int[] subVertexMap;      // (compute_statistics: vertex id of the mesh to that of the component's own mesh, -1 outside it)
		double areaDiag;
		AxisAlignedBox3d finiteBounds;

		AxisAlignedBox3d finite_triangle_bounds(IEnumerable<int> triangles)
		{
			AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
			Vector3d a = Vector3d.Zero, b = Vector3d.Zero, cc = Vector3d.Zero;
			foreach (int t in triangles) {
				Mesh.GetTriVertices(t, ref a, ref b, ref cc);
				if (a.IsFinite && b.IsFinite && cc.IsFinite) {
					box.Contain(a); box.Contain(b); box.Contain(cc);
				}
			}
			return box;
		}

		void compute_statistics(Component c, bool stopWhenCertain)
		{
			int NC = c.triangles.Count;
			c.inFacing = c.outFacing = 0;
            double dist = 2 * finiteBounds.DiagonalLength;

            // only want to raycast triangles in this: with more than one component through a tree of its own (the triangles of c in a mesh of their own, triangle i of it
            // is c.triangles[i], the vertex positions the same bits), not through the tree of the whole mesh with a filter: the rays of a thin walled stack of surfaces
            // meet the boxes of every other component on the way (#2431). The nearest hit among the triangles of c is the same set of candidates; two hits at
            // exactly the same distance (a coplanar copy of a triangle in the component) are told apart by the order of the tree, as before
            bool own = Components.Count > 1;
            DMeshAABBTree3 tree = null;
            OrientationRayTree rayTree = null; int[] treeOrder = null;
            if (SplitLongTriangles ?? OrientationRayTree.Worthwhile(Mesh, c.triangles)) {
                // (the position in the order is the tie rule: the index in the component's own mesh, or the triangle id)
                treeOrder = c.triangles.ToArray();
                if (!own) Array.Sort(treeOrder);
                rayTree = new OrientationRayTree(Mesh, treeOrder);
                Interlocked.Increment(ref rayTreeComponents);
            }
            if (own && rayTree == null) {
                // (the vertices shared as in the mesh: one id map for all components, entries reset after each, so no array of the size of the mesh per component)
                if (subVertexMap == null) {
                    subVertexMap = new int[Mesh.MaxVertexID];
                    for (int v = 0; v < subVertexMap.Length; ++v) subVertexMap[v] = -1;
                }
                var sub = new DMesh3(false, false, false, false);
                var used = new List<int>();
                bool subOk = true;
                foreach (int t in c.triangles) {
                    Index3i tri = Mesh.GetTriangle(t);
                    Index3i mapped = Index3i.Zero;
                    for (int j = 0; j < 3; ++j) {
                        int v = tri[j];
                        if (subVertexMap[v] < 0) {
                            subVertexMap[v] = sub.AppendVertex(Mesh.GetVertex(v));
                            used.Add(v);
                        }
                        mapped[j] = subVertexMap[v];
                    }
                    // (the triangles of a mesh are a valid subset: this always appends; a refusal would shift the ids, so that case takes the filter path)
                    if (sub.AppendTriangle(mapped) != sub.TriangleCount - 1) { subOk = false; break; }
                }
                foreach (int v in used) subVertexMap[v] = -1;
                if (subOk)
                    tree = new DMeshAABBTree3(sub, true);
                else
                    own = false;
            }
            if (own == false && rayTree == null) {
                tree = Spatial;
                // (the only component has all triangles: nothing to leave out)
                tree.TriangleFilterF = null;
                if (NC < Mesh.TriangleCount) {
                    HashSet<int> tris = new HashSet<int>(c.triangles);
                    tree.TriangleFilterF = tris.Contains;
                }
            }

            // We want to try to figure out what is 'outside' relative to the world.
            // Assumption is that faces we can hit from far away should be oriented outwards.
            // So, for each triangle we construct far-away points in positive and negative normal
            // direction, then raycast back towards the triangle. If we hit the triangle from
            // one side and not the other, that is evidence we should keep/reverse that triangle.
            // If it is not hit, or hit from both, that does not provide any evidence.
            // We collect up this keep/reverse evidence and use the larger to decide on the global orientation.

            // per triangle its area, 0 if it can give no evidence, and what the rays say (1: hit from the front, -1: from the back)
            double[] areas = new double[NC];
            sbyte[] evidence = new sbyte[NC];
            gParallel.BlockStartEnd(0, NC - 1, (a, b) => {
                for (int i = a; i <= b; ++i) {
                    Vector3d normal, centroid; double area;
                    Mesh.GetTriInfo(c.triangles[i], out normal, out area, out centroid);
                    // (area / diag against factor * diag: no overflow of diag^2 for huge coordinates)
                    if (area == 0 || area / areaDiag < DegenerateAreaFactor * areaDiag)
                        continue;
                    // (a triangle with a non-finite vertex gives no evidence: its NaN normal made the ray query throw,
                    // eg MeshAutoRepair with an infinite vertex, docs/ROBUSTNESS_SWEEP.md R11)
                    if (normal.IsFinite == false || centroid.IsFinite == false || double.IsInfinity(area) || double.IsNaN(area))
                        continue;
                    areas[i] = area;
                }
            });

            Action<int> look = (i) => {
                if (areas[i] == 0)
                    return;
                int ti = c.triangles[i];
                Vector3d normal, centroid; double area;
                Mesh.GetTriInfo(ti, out normal, out area, out centroid);

                // construct far away points
                Vector3d pos_pt = centroid + dist * normal;
                Vector3d neg_pt = centroid - dist * normal;

                // raycast towards triangle from far-away point
                int self = own ? i : ti;
                int hit_pos, hit_neg;
                if (rayTree != null) {
                    self = ti;
                    int hp = rayTree.FindNearestHit(new Ray3d(pos_pt, -normal)), hn = rayTree.FindNearestHit(new Ray3d(neg_pt, normal));
                    hit_pos = hp < 0 ? DMesh3.InvalidID : treeOrder[hp]; hit_neg = hn < 0 ? DMesh3.InvalidID : treeOrder[hn];
                } else {
                    hit_pos = tree.FindNearestHitTriangle(new Ray3d(pos_pt, -normal));
                    hit_neg = tree.FindNearestHitTriangle(new Ray3d(neg_pt, normal));
                }
                if (hit_pos != self && hit_neg != self)
                    return;       // no evidence
                if (hit_pos == self && hit_neg == self)
                    return;       // no evidence (?)

                evidence[i] = (hit_neg == self) ? (sbyte)-1 : (sbyte)1;
            };

            if (stopWhenCertain == false || NC < MinTrianglesOfRounds || sum_in_rounds(c, areas, evidence, look, rayTree == null ? tree : null, own) == false) {
                if (stopWhenCertain == false || NC < MinTrianglesOfRounds)
                    gParallel.BlockStartEnd(0, NC - 1, (a, b) => {
                        for (int i = a; i <= b; ++i)
                            look(i);
                    });
                // summed serially in a fixed order, so that the result does not depend on the thread schedule
                c.inFacing = c.outFacing = 0;
                for (int i = 0; i < NC; ++i) {
                    if (evidence[i] < 0)
                        c.inFacing += areas[i];
                    else if (evidence[i] > 0)
                        c.outFacing += areas[i];
                }
                RaysAskedFor += NC;
            }

            if (own == false && rayTree == null)
                tree.TriangleFilterF = null;
        }



		/// <summary>
		/// Reverse each component (from OrientComponents) that is hit from outside on its back side more than
		/// on its front side (area weighted). Does nothing if OrientComponents() was not called; if Mesh was changed or
		/// set to another mesh since, that is called again first.
		/// </summary>
		public void SolveGlobalOrientation()
		{
			compute_statistics(FullSumsForTests == false);
			MeshEditor editor = new MeshEditor(Mesh);
			AxisAlignedBox3d bounds = finiteBounds;
			double diag = areaDiag;
			var inward = Components.FindAll(c => is_inward(c, diag));
			finiteBounds = bounds;
			areaDiag = diag;
			foreach (Component c in inward)
				editor.ReverseTriangles(c.triangles);
			componentsStamp = Mesh.ShapeTimestamp;      // (the parts are still the same)
		}

		// By the rays. Without any evidence (all triangles of c are too small for the size of the whole mesh, or no ray tells its sides apart) they are asked again at the size of c, and then the exact
		// sign of its volume, if it is closed. A closed one whose two sides lie on each other up to the rounding goes by that sign at once: rays meet one side or the other by chance there
		bool is_inward(Component c, double wholeDiag)
		{
			AxisAlignedBox3d bounds = finite_triangle_bounds(c.triangles);
			bool closed = is_closed(c, bounds.DiagonalLength, out bool flat);
			int sign = closed && flat ? MeshPostRepairCleanup.volume_sign(Mesh, c.triangles.ToArray()) : 0;
			if (sign != 0)
				return sign < 0;
			double inFacing = c.inFacing, outFacing = c.outFacing;
			if (inFacing == 0 && outFacing == 0 && bounds.DiagonalLength < wholeDiag) {
				finiteBounds = bounds;
				areaDiag = bounds.DiagonalLength;
				compute_statistics(c, FullSumsForTests == false);
				inFacing = c.inFacing;
				outFacing = c.outFacing;
				c.inFacing = c.outFacing = 0;		// (the sums stay those of ComputeStatistics)
			}
			if (inFacing > 0 || outFacing > 0 || closed == false || flat)
				return inFacing > outFacing;
			return MeshPostRepairCleanup.volume_sign(Mesh, c.triangles.ToArray()) < 0;
		}

		// flat: its volume is rounding noise for its area and size (as MeshPostRepairCleanup)
		bool is_closed(Component c, double diag, out bool flat)
		{
			flat = false;
			double volume = 0, area = 0;
			Vector3d o = Mesh.GetVertex(Mesh.GetTriangle(c.triangles[0]).a);
			foreach (int t in c.triangles) {
				Index3i te = Mesh.GetTriEdges(t), tv = Mesh.GetTriangle(t);
				if (Mesh.IsBoundaryEdge(te.a) || Mesh.IsBoundaryEdge(te.b) || Mesh.IsBoundaryEdge(te.c))
					return false;
				Vector3d a = Mesh.GetVertex(tv.a) - o, b = Mesh.GetVertex(tv.b) - o, e = Mesh.GetVertex(tv.c) - o;
				volume += a.Dot(b.Cross(e));
				area += Mesh.GetTriArea(t);
			}
			flat = Math.Abs(volume) <= MeshPostRepairCleanup.NoVolume * area * diag;
			return MathUtil.IsFinite(volume) && MathUtil.IsFinite(area);
		}


	}
}
