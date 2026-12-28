// Copyright (c) Ryan Schmidt (rms@gradientspace.com) - All Rights Reserved
// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using g3;

namespace gs
{
	/// <summary>
	/// Remove geometrically duplicate triangles, in place: triangles whose three vertex positions match
	/// those of another triangle within VertexTolerance (the vertices may be different, unwelded ones). Any one-to-one
	/// matching of the corners with every pair within VertexTolerance counts.
	/// Of each duplicate set the first triangle (lowest id) is kept. With CheckOrientation (default) only
	/// duplicates facing the same way are removed; oppositely oriented pairs are kept (see
	/// MeshPostRepairCleanup, which removes two-sided pairs that share vertices).
	/// </summary>
	public class RemoveDuplicateTriangles
	{
		public DMesh3 Mesh;

		/// <summary>
		/// maximum distance between corresponding vertices of duplicate triangles (they must be nearer than this; 0: triangles
		/// with exactly the same corners). A finite value is an absolute distance; one near the rounding of the coordinates can miss exact copies. NaN (default): relative to the mesh, MathUtil.ZeroTolerancef times the diagonal of the
		/// bounds of its triangles (the 1.0.324 value 1e-6 for a mesh of diagonal 1); see EffectiveVertexTolerance
		/// </summary>
		public double VertexTolerance = double.NaN;

		/// <summary> the vertex tolerance the last Apply() used (model units) </summary>
		public double EffectiveVertexTolerance { get; private set; }
		internal int SearchRefinements;		// (tests) how many times the cells of the search were made finer
        /// <summary> if true, only remove duplicates whose normals agree (dot &gt;= 0.99; with VertexTolerance 0: whose corners run the same way round) </summary>
        public bool CheckOrientation = true;

        /// <summary> number of triangles removed by the last Apply() </summary>
        public int Removed = 0;

		public RemoveDuplicateTriangles(DMesh3 mesh)
		{
			Mesh = mesh;
		}


		/// <summary> remove the duplicates (vertices left unused are removed too); always returns true </summary>
		public virtual bool Apply() {
            Removed = 0;

            double VertexTolerance = double.IsNaN(this.VertexTolerance)
                ? MeshScaleTolerance.Relative(Mesh, MathUtil.ZeroTolerancef) : this.VertexTolerance;
            EffectiveVertexTolerance = VertexTolerance;
            if (VertexTolerance == 0) {
                remove_exact();
                return true;
            }
            double merge_r2 = VertexTolerance * VertexTolerance;

            // construct hash table for edge midpoints
            TriCentroids pointset = new TriCentroids() { Mesh = this.Mesh };
			PointSetHashtable hash = new PointSetHashtable(pointset);
            int hashN = (Mesh.TriangleCount > 100000) ? 128 : 64;
            // FindInBall needs cells at least VertexTolerance wide: duplicates in a small region have centroids
            // that span far less than hashN * VertexTolerance
            AxisAlignedBox3d bounds = BoundsUtil.Bounds(pointset);
            double cellSize = bounds.MaxDim / hashN;
            if (VertexTolerance > cellSize) cellSize = VertexTolerance;
            hash.BuildForBalls(cellSize, bounds.Min, Math.Abs(VertexTolerance));
            SearchRefinements = hash.Refinements;

            Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
            Vector3d x = Vector3d.Zero, y = Vector3d.Zero, z = Vector3d.Zero;

            int MaxTriID = Mesh.MaxTriangleID;

			// remove duplicate triangles
			int[] buffer = new int[1024];
            for ( int tid = 0; tid < MaxTriID; ++tid ) {
                if (!Mesh.IsTriangle(tid))
                    continue;

                Vector3d centroid = Mesh.GetTriCentroid(tid);
				int N;
				while (hash.FindInBall(centroid, VertexTolerance, buffer, out N) == false)
					buffer = new int[2 * buffer.Length];        // too many points for the buffer: grow it
				if (N == 1 && buffer[0] != tid)
					throw new Exception("RemoveDuplicateTriangles.Apply: how could this happen?!");
				if (N <= 1)
					continue;  // unique edge

				Mesh.GetTriVertices(tid, ref a, ref b, ref c);
                Vector3d n = MathUtil.Normal(a, b, c);

				for (int i = 0; i < N; ++i) {
					if (buffer[i] != tid) {
                        Mesh.GetTriVertices(buffer[i], ref x, ref y, ref z);
                        if (is_same_triangle(ref a, ref b, ref c, ref x, ref y, ref z, merge_r2) == false)
                            continue;
                        if (CheckOrientation && n.Dot(MathUtil.Normal(x, y, z)) < 0.99)
                            continue;
                        if (Mesh.RemoveTriangle(buffer[i], true, false) == MeshResult.Ok)
                            ++Removed;
					}
				}
			}

			return true;
		}



		// VertexTolerance 0: the triangles with the same three corners, whatever their order (their centroids can differ by rounding, so the search above would miss some)
		void remove_exact()
		{
			var kept = new Dictionary<Corners, int>();      // which sides of the triangles stay (1 and 2; without a side: 1)
			Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
			for (int tid = 0; tid < Mesh.MaxTriangleID; ++tid) {
				if (!Mesh.IsTriangle(tid))
					continue;
				Mesh.GetTriVertices(tid, ref a, ref b, ref c);
				var key = new Corners(a, b, c, out bool turned);
				int side = CheckOrientation && turned ? 2 : 1;
				kept.TryGetValue(key, out int sides);
				if ((sides & side) != 0 && Mesh.RemoveTriangle(tid, true, false) == MeshResult.Ok)
					++Removed;
				else
					kept[key] = sides | side;
			}
		}

		// three points in ascending order (-0 as 0)
		struct Corners : IEquatable<Corners>
		{
			readonly Vector3d p, q, r;
			// turned: does a, b, c run the other way round than the ordered corners (exact, unlike normals; false if two of them are the same point)
			public Corners(Vector3d a, Vector3d b, Vector3d c, out bool turned)
			{
				turned = false;
				a = no_negative_zero(a); b = no_negative_zero(b); c = no_negative_zero(c);
				if (b.CompareTo(a) < 0) { Vector3d t = a; a = b; b = t; turned = !turned; }
				if (c.CompareTo(b) < 0) { Vector3d t = b; b = c; c = t; turned = !turned; }
				if (b.CompareTo(a) < 0) { Vector3d t = a; a = b; b = t; turned = !turned; }
				if (a == b || b == c)
					turned = false;
				p = a; q = b; r = c;
			}
			static Vector3d no_negative_zero(Vector3d v) { return new Vector3d(v.x + 0.0, v.y + 0.0, v.z + 0.0); }
			public bool Equals(Corners o) { return p == o.p && q == o.q && r == o.r; }
			public override bool Equals(object o) { return o is Corners && Equals((Corners)o); }
			public override int GetHashCode() { unchecked { return (p.GetHashCode() * 16777619 ^ q.GetHashCode()) * 16777619 ^ r.GetHashCode(); } }
		}


		// is there a one-to-one matching of the corners with every pair within the tolerance? All 6 assignments are tried: the first
		// partner within tolerance for a is not always the one that lets b and c match (#1816); a pair of exact duplicates matches as before
		bool is_same_triangle(ref Vector3d a, ref Vector3d b, ref Vector3d c,
                              ref Vector3d x, ref Vector3d y, ref Vector3d z, double tolSqr) {
            double ax = a.DistanceSquared(x), ay = a.DistanceSquared(y), az = a.DistanceSquared(z);
            double bx = b.DistanceSquared(x), by = b.DistanceSquared(y), bz = b.DistanceSquared(z);
            double cx = c.DistanceSquared(x), cy = c.DistanceSquared(y), cz = c.DistanceSquared(z);
            return (ax < tolSqr && by < tolSqr && cz < tolSqr)
                || (ax < tolSqr && bz < tolSqr && cy < tolSqr)
                || (ay < tolSqr && bx < tolSqr && cz < tolSqr)
                || (ay < tolSqr && bz < tolSqr && cx < tolSqr)
                || (az < tolSqr && bx < tolSqr && cy < tolSqr)
                || (az < tolSqr && by < tolSqr && cx < tolSqr);
		}



		// present mesh tri centroids as a PointSet
		class TriCentroids : IPointSet {
			public DMesh3 Mesh;

			public int VertexCount { get { return Mesh.TriangleCount; } }
			public int MaxVertexID { get { return Mesh.MaxTriangleID; } }

			public bool HasVertexNormals { get { return false; } }
			public bool HasVertexColors { get { return false; } }

			public Vector3d GetVertex(int i) { return Mesh.GetTriCentroid(i); }
			public Vector3f GetVertexNormal(int i) { return Vector3f.AxisY; }
			public Vector3f GetVertexColor(int i) { return Vector3f.One; }

			public bool IsVertex(int tID) { return Mesh.IsTriangle(tID); }

			// iterators allow us to work with gaps in index space
			public System.Collections.Generic.IEnumerable<int> VertexIndices() {
				return Mesh.TriangleIndices();
			}

            public int Timestamp { get { return Mesh.Timestamp; } }

        }



	}
}
