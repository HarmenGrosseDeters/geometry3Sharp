// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Numerics;
using System.Runtime.CompilerServices;

namespace g3
{
    // P3: point identity, exact and approximate coordinates of the points
    internal partial class ExactMeshArrangement
    {
        /// <summary> how a point is constructed </summary>
        internal enum PointKind : byte
        {
            Input = 0,          // an input vertex (A = point id): its coordinates are exact doubles
            Rational = 1,       // given exactly (AddPoint); A = point id
            EdgePlane = 2,      // edge A (EdgeKey of two input points) crossing plane B (plane key)
            Segments = 3,       // edges A, B (EdgeKeys of input points, A < B) crossing, in a common plane, projected by dropping axis C
            Planes = 4          // the planes A < B < C (plane keys)
        }

        /// <summary> construction of a point: equal keys give the same point (but equal points can have different keys) </summary>
        internal struct PointKey : IEquatable<PointKey>, IComparable<PointKey>
        {
            public readonly PointKind Kind;
            public readonly long A, B, C;
            public PointKey(PointKind kind, long a, long b, long c) { Kind = kind; A = a; B = b; C = c; }

            public bool Equals(PointKey o) { return Kind == o.Kind && A == o.A && B == o.B && C == o.C; }
            public override bool Equals(object obj) { return obj is PointKey && Equals((PointKey)obj); }
            public override int GetHashCode() { return Mixed(); }
            /// <summary> the hash of the key (unseeded: three SplitMix64 rounds), also for choosing a shard, which is not a hash container </summary>
            [MethodImpl(JitHints.Optimize)]
            internal int Mixed()
            {
                ulong h = (ulong)Kind;
                h = mix(h ^ (ulong)A);
                h = mix(h ^ (ulong)B);
                h = mix(h ^ (ulong)C);
                return (int)h ^ (int)(h >> 32);
            }
            [MethodImpl(JitHints.Optimize)]
            static ulong mix(ulong z)
            {
                // SplitMix64 finalizer
                z += 0x9E3779B97F4A7C15UL;
                z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9UL;
                z = (z ^ (z >> 27)) * 0x94D049BB133111EBUL;
                return z ^ (z >> 31);
            }
            [MethodImpl(JitHints.Optimize)]
            public int CompareTo(PointKey o)
            {
                if (Kind != o.Kind) return Kind.CompareTo(o.Kind);
                if (A != o.A) return A.CompareTo(o.A);
                if (B != o.B) return B.CompareTo(o.B);
                return C.CompareTo(o.C);
            }
        }

        internal sealed class ExactBox
        {
            public readonly ExactPoint3 P;
            /// <summary> the point is an integer point whose coordinates are doubles (D, exactly) </summary>
            public readonly bool IsDouble;
            public readonly Vector3d D;
            [MethodImpl(JitHints.Optimize)]
            public ExactBox(ExactPoint3 p)
            {
                P = p;
                IsDouble = FixedPoint3.DoubleOf(p, out D);
            }
        }

        /// <summary> integer grid offset: input coordinate = (point + Center) * 2^ScaleExp (keeps the filters' error bounds small) </summary>
        public BigInteger[] Center = { BigInteger.Zero, BigInteger.Zero, BigInteger.Zero };
        double[] centerD = new double[3];   // Center, exactly (a double)
        // per point: double approximation (grid units), a bound on the error of each coordinate, the construction,
        // the exact point (when computed); input points also have their input coordinates
        ChunkedList<Vector3d> approx = new ChunkedList<Vector3d>();
        ChunkedList<double> approxErr = new ChunkedList<double>();
        ChunkedList<PointKey> keys = new ChunkedList<PointKey>();
        // The exact point of each id, once computed: in fixed width if it fits (docs/internal/design/FIXED_WIDTH_EXACT_POINTS.md;
        // no objects for the GC to trace or copy), else as an ExactBox. exactRef[id]: 0 = not computed yet, r > 0 = slot
        // r - 1 of fixedPoints, -1 = exactPoints[id]. It is published with Volatile.Write after its data is written.
        ChunkedList<int> exactRef = new ChunkedList<int>();
        FixedPointStore fixedPoints = new FixedPointStore();
        ChunkedList<ExactBox> exactPoints = new ChunkedList<ExactBox>();
        /// <summary>
        /// for tests: store all exact points as BigInteger (ExactBox), the code before the fixed-width points. Only
        /// before the first point: equality of exact points relies on the representation being a function of the value.
        /// (A second Compute empties the point tables, so the value can be changed again between two Computes.)
        /// </summary>
        internal bool FixedWidthPoints
        {
            get { return fixedWidthPoints; }
            set {
                if (PointCount > 0 && value != fixedWidthPoints)
                    throw new InvalidOperationException("ExactMeshArrangement: FixedWidthPoints changed after points were added");
                fixedWidthPoints = value;
            }
        }
        bool fixedWidthPoints = true;
        ChunkedList<Vector3d> inputCoords = new ChunkedList<Vector3d>();
        int nextPoint;
        // implicit point ids by construction and rational point ids by value, in shards (by hash) so that threads adding
        // points rarely wait for each other (the classification adds the pieces' centroids in parallel)
        const int Shards = 64;
        /// <summary>
        /// for tests (issue 789): a salt for the hashes of exact points (0: their own hashes). The hash of an exact
        /// point is seeded per process on .NET (BigInteger.GetHashCode); a non-zero salt scrambles the hashes of the
        /// rational and fixed-width points (their shard and their bucket in it, and the hash of ExactIdComparer in the merge) and the
        /// shard of the implicit points (their bucket keeps PointKey's own hash, which is not seeded), so that a test
        /// can show that no result depends on them. SingleShard puts every point into the first shard. Both are set
        /// before the first point is added.
        /// </summary>
        internal int HashSalt;
        internal bool SingleShard;
        [MethodImpl(JitHints.Optimize)]
        int salted(int h) { return salted(h, HashSalt); }
        [MethodImpl(JitHints.Optimize)]
        static int salted(int h, int salt)
        {
            if (salt == 0)
                return h;
            ulong z = (uint)(h ^ salt) * 0x9E3779B97F4A7C15UL;
            z = (z ^ (z >> 29)) * 0xBF58476D1CE4E5B9UL;
            return (int)(z ^ (z >> 32));
        }
        [MethodImpl(JitHints.Optimize)]
        int shard_of(int h) { return SingleShard ? 0 : (h & 0x7FFFFFFF) % Shards; }
        Dictionary<PointKey, int>[] keyIndex = make_shards<PointKey>();
        Dictionary<HashedPoint, int>[] rationalIndex = make_shards<HashedPoint>();
        Dictionary<FixedKey, int>[] fixedIndex = make_shards<FixedKey>();
        static Dictionary<T, int>[] make_shards<T>()
        {
            var d = new Dictionary<T, int>[Shards];
            for (int i = 0; i < Shards; ++i)
                d[i] = new Dictionary<T, int>();
            return d;
        }

        // an exact point as the key of a shard of rationalIndex: the (salted) hash of its four BigIntegers is a hash value, which stays inside
        // GetHashCode (a hash value only reaches a hash container); the shard is chosen by ExactPoint3.ShardBits, unseeded
        readonly struct HashedPoint : IEquatable<HashedPoint>
        {
            public readonly ExactPoint3 P;
            readonly int salt;
            public HashedPoint(ExactPoint3 p, int salt) { P = p; this.salt = salt; }
            public bool Equals(HashedPoint o) { return P.Equals(o.P); }
            public override bool Equals(object o) { return o is HashedPoint h && Equals(h); }
            public override int GetHashCode() { return salted(P.GetHashCode(), salt); }
        }
        // a point in fixed width with its hash (computed once, outside the lock)
        // (the limbs only: IsDouble and D are not set in the key)
        struct FixedKey : IEquatable<FixedKey>
        {
            FixedPoint3 P;
            public readonly int Hash;
            public FixedKey(ref FixedPoint3 p, int hash) { P = p; Hash = hash; }
            public bool Equals(FixedKey o)
            {
                return Hash == o.Hash && FixedPoint3.SameValue(ref P, ref o.P);
            }
            public override bool Equals(object o) { return o is FixedKey k && Equals(k); }
            public override int GetHashCode() { return Hash; }
        }
        // canonical id of each point after merge_points (null before), for ids below its length
        int[] canonical;

        public int PointCount { get { return System.Threading.Volatile.Read(ref nextPoint); } }

        /// <summary> the id that stands for all points equal to this one (after Compute: every id in Output is canonical) </summary>
        [MethodImpl(JitHints.Optimize)]
        public int Canonical(int id)
        {
            int[] c = canonical;
            return (c != null && id < c.Length) ? c[id] : id;
        }

        internal PointKind KindOf(int id) { return keys[id].Kind; }
        /// <summary> for tests: the exact point is an integer point with double coordinates (the predicates' double path) </summary>
        internal bool IsExactDouble(int id)
        {
            int r = exact_ref(id);
            return (r > 0) ? fixedPoints[r - 1].IsDouble : exactPoints[id].IsDouble;
        }
        /// <summary> the exact point of id as an integer point with double coordinates (d), if it is one </summary>
        internal bool TryExactDouble(int id, out Vector3d d) { return exact_double(id, exact_ref(id), out d); }
        /// <summary> for tests: the exact point is stored in fixed width </summary>
        internal bool IsExactFixed(int id) { return exact_ref(id) > 0; }
        /// <summary> exact storage reference of id (&gt; 0: 1-based index into FixedPoint, -1: BigInteger exactPoints) </summary>
        internal int ExactRef(int id) { return exact_ref(id); }
        /// <summary> for tests (after Compute): whether the exact point of id was materialized without triggering computation </summary>
        internal bool HasExact(int id) { return exactRef[id] != 0; }
        /// <summary> for tests (after Compute): whether triangle ti materialized its exact EdgePlanes without triggering computation </summary>
        internal bool HasEdgePlanes(int ti)
        {
            InputTriangle.PlaneData d = triPlanes[ti];
            return d != null && d.EdgePlanes != null;
        }
        /// <summary> fixed-width exact point by positive reference r from ExactRef </summary>
        internal ref FixedPoint3 FixedPoint(int r) { return ref fixedPoints[r - 1]; }
        internal double ApproxError(int id) { return approxErr[id]; }
        internal Vector3d Approx(int id) { return approx[id]; }

        int new_id()
        {
            return System.Threading.Interlocked.Increment(ref nextPoint) - 1;
        }

        [MethodImpl(JitHints.Optimize)]
        void store(int id, Vector3d a, double e, PointKey key)
        {
            approx.Set(id, a);
            approxErr.Set(id, e);
            keys.Set(id, key);
            exactRef.Set(id, 0);
        }

        // store the exact point x of id and publish it (thread-safe: two threads may store the same value, either
        // reference is valid); returns its exactRef value
        [MethodImpl(JitHints.Optimize)]
        int publish_exact(int id, ExactPoint3 x)
        {
            FixedPoint3 f;
            int r;
            if (FixedWidthPoints && FixedPoint3.TryCreate(x, out f)) {
                r = fixedPoints.Add(ref f) + 1;
            } else {
                exactPoints.Set(id, new ExactBox(x));
                r = -1;
            }
            System.Threading.Volatile.Write(ref exactRef.Ref(id), r);
            return r;
        }
        [MethodImpl(JitHints.Optimize)]
        int publish_exact(int id, ref FixedPoint3 f)
        {
            int r = fixedPoints.Add(ref f) + 1;
            System.Threading.Volatile.Write(ref exactRef.Ref(id), r);
            return r;
        }

        /// <summary>
        /// id of an exactly given point, a new one if it is not known yet (thread-safe). For use after Compute
        /// (e.g. external queries and tests); the id is invalid after the next Compute. Not supported before the first
        /// Compute (see Compute).
        /// </summary>
        [MethodImpl(JitHints.Optimize)]
        public int AddPoint(ExactPoint3 p)
        {
            Vector3d a = p.ApproxVector3d();
            double e = (p.W.IsOne ? 1 : 4) * U * max_abs(a) + Tiny;
            FixedPoint3 f;
            if (FixedWidthPoints && FixedPoint3.TryCreateLimbs(p, out f)) {
                // (the representation is a function of the value: a point in this index is never in the other)
                var fk = new FixedKey(ref f, salted(f.Hash()));
                var fshard = fixedIndex[shard_of(fk.Hash)];
                lock (fshard) {
                    int id;
                    if (fshard.TryGetValue(fk, out id))
                        return id;
                    id = new_id();
                    store(id, a, e, new PointKey(PointKind.Rational, id, 0, 0));
                    f.SetDouble(p);
                    publish_exact(id, ref f);
                    fshard[fk] = id;
                    return id;
                }
            }
            var hp = new HashedPoint(p, HashSalt);
            var shard = rationalIndex[shard_of(salted(p.ShardBits()))];
            lock (shard) {
                int id;
                if (shard.TryGetValue(hp, out id))
                    return id;
                id = new_id();
                store(id, a, e, new PointKey(PointKind.Rational, id, 0, 0));
                publish_exact(id, p);
                // published after the point is stored: other threads only see the id once its data is valid
                shard[hp] = id;
                return id;
            }
        }

        // #4570 Cure 2, part (b): direct-mapped thread-local read cache in front of keyIndex.
        // Entries map immutable PointKey -> assigned point id within a single Compute() phase (no eviction invalidation needed).
        internal sealed class KeyCache
        {
            struct Entry
            {
                public PointKey Key;
                public int IdPlusOne;
            }

            readonly Entry[] entries;
            readonly int mask;

            public KeyCache(int sizePow2)
            {
                entries = new Entry[sizePow2];
                mask = sizePow2 - 1;
            }

            internal static int ClampPow2(int n, int minPow2, int maxPow2)
            {
                int p = minPow2;
                while (p < n && p < maxPow2)
                    p <<= 1;
                return p;
            }

            [MethodImpl(JitHints.Optimize | MethodImplOptions.AggressiveInlining)]
            public bool TryGet(in PointKey key, int hash, out int id)
            {
                ref Entry e = ref entries[hash & mask];
                if (e.IdPlusOne != 0 && e.Key.Equals(key)) {
                    id = e.IdPlusOne - 1;
                    return true;
                }
                id = -1;
                return false;
            }

            [MethodImpl(JitHints.Optimize | MethodImplOptions.AggressiveInlining)]
            public void Put(in PointKey key, int hash, int id)
            {
                ref Entry e = ref entries[hash & mask];
                e.Key = key;
                e.IdPlusOne = id + 1;
            }
        }

        // id of an implicit point (thread-safe); a, e: its approximation and error bound
        [MethodImpl(JitHints.Optimize)]
        int add_implicit(PointKey key, Vector3d a, double e, bool hasHash = false, int hash = 0)
        {
            bool hasExact = false;
            ExactPoint3 x = default(ExactPoint3);
            if (finite(a) == false || double.IsNaN(e) || double.IsInfinity(e)) {
                // out of the double range (or no usable bound): from the exact point
                PredicateStats.Call(PredicateStats.Kind.ArrImplicitOverflow);
                x = compute_exact(key, true);
                hasExact = true;
                a = x.ApproxVector3d();
                e = 4 * U * max_abs(a) + Tiny;
            }
            var index = keyIndex;
            if (index == null) {
                if (inCompute)
                    throw new InvalidOperationException("keyIndex was already released");
                index = keyIndex = make_shards<PointKey>();
            }
            int keyHash = hasHash ? hash : key.Mixed();
            var shard = index[shard_of(salted(keyHash))];
            lock (shard) {
                int id;
                if (shard.TryGetValue(key, out id))
                    return id;
                id = new_id();
                store(id, a, e, key);
                if (hasExact)
                    publish_exact(id, x);
                shard[key] = id;
                return id;
            }
        }

        /// <summary> the exact point (computed when first needed; thread-safe) </summary>
        [MethodImpl(JitHints.Optimize)]
        public ExactPoint3 Exact(int id)
        {
            int r = exact_ref(id);
            return (r > 0) ? fixedPoints[r - 1].ToExact() : exactPoints[id].P;
        }

        // the exactRef value of id, computing the exact point when first needed (thread-safe)
        [MethodImpl(JitHints.Optimize)]
        int exact_ref(int id)
        {
            int r = System.Threading.Volatile.Read(ref exactRef.Ref(id));
            if (r != 0)
                return r;
            PredicateStats.Call(PredicateStats.Kind.ArrExactPoint);
            PointKey key = keys[id];
            return publish_exact(id, (key.Kind == PointKind.Input) ? input_exact(inputCoords[id]) : compute_exact(key, true));
        }

        // the exact point of id as an integer point with double coordinates, if it is one
        [MethodImpl(JitHints.Optimize)]
        bool exact_double(int id, int r, out Vector3d d)
        {
            if (r > 0) {
                ref FixedPoint3 f = ref fixedPoints[r - 1];
                d = f.D;
                return f.IsDouble;
            }
            ExactBox b = exactPoints[id];
            d = b.D;
            return b.IsDouble;
        }

        /// <summary> the exact points of a and b are equal (both computed when needed) </summary>
        [MethodImpl(JitHints.Optimize)]
        internal bool ExactEquals(int a, int b)
        {
            int ra = exact_ref(a), rb = exact_ref(b);
            if (ra > 0 && rb > 0)
                return FixedPoint3.SameValue(ref fixedPoints[ra - 1], ref fixedPoints[rb - 1]);
            if (ra > 0 || rb > 0)
                return false;       // (the representation is a function of the value)
            return exactPoints[a].P.Equals(exactPoints[b].P);
        }


        // point ids compared by their exact points
        internal sealed class ExactIdComparer : IEqualityComparer<int>
        {
            readonly ExactMeshArrangement arr;
            public ExactIdComparer(ExactMeshArrangement arr) { this.arr = arr; }
            public bool Equals(int a, int b) { return a == b || arr.ExactEquals(a, b); }
            [MethodImpl(JitHints.Optimize)]
            public int GetHashCode(int id)
            {
                int r = arr.exact_ref(id);
                return arr.salted((r > 0) ? arr.fixedPoints[r - 1].Hash() : arr.exactPoints[id].P.GetHashCode());
            }
        }

        // the grid point of input coordinates
        ExactPoint3 input_exact(Vector3d v)
        {
            return ExactPoint3.FromInteger(GridValue(v.x, 0), GridValue(v.y, 1), GridValue(v.z, 2));
        }

        /// <summary> the grid coordinate (relative to Center) of the input coordinate v on axis k, exactly </summary>
        [MethodImpl(JitHints.Optimize)]
        public BigInteger GridValue(double v, int k)
        {
            BigInteger m; int e;
            ExactPoint3.Decompose(v, out m, out e);
            return (m.IsZero ? BigInteger.Zero : (m << (e - ScaleExp))) - Center[k];
        }

        // the point of a construction, canonical if reduce (else W > 0 but not reduced, cheaper)
        [MethodImpl(JitHints.Optimize)]
        ExactPoint3 compute_exact(PointKey key, bool reduce)
        {
            BigInteger x, y, z, w;
            switch (key.Kind) {
                case PointKind.EdgePlane:
                    edge_plane_exact(Exact((int)(key.A >> 32)), Exact((int)(key.A & 0xFFFFFFFF)), PlaneOf((int)key.B), out x, out y, out z, out w);
                    break;
                case PointKind.Segments:
                    segments_exact(Exact((int)(key.A >> 32)), Exact((int)(key.A & 0xFFFFFFFF)),
                        Exact((int)(key.B >> 32)), Exact((int)(key.B & 0xFFFFFFFF)), (int)key.C, out x, out y, out z, out w);
                    break;
                case PointKind.Planes:
                    planes_exact(PlaneOf((int)key.A), PlaneOf((int)key.B), PlaneOf((int)key.C), out x, out y, out z, out w);
                    break;
                default:
                    throw new InvalidOperationException("ExactMeshArrangement: rational point without its value");
            }
            return reduce ? ExactPoint3.Create(x, y, z, w) : ExactPoint3.CreateUnreduced(x, y, z, w);
        }

        // where the segment P-Q crosses the plane (the endpoints are on opposite sides): (s_p Q - s_q P) / (s_p - s_q)
        // with s the plane values (homogeneous)
        [MethodImpl(JitHints.Optimize)]
        static void edge_plane_exact(ExactPoint3 P, ExactPoint3 Q, Plane plane, out BigInteger x, out BigInteger y, out BigInteger z, out BigInteger w)
        {
            BigInteger sp = plane.A * P.X + plane.B * P.Y + plane.C * P.Z - plane.D * P.W;
            BigInteger sq = plane.A * Q.X + plane.B * Q.Y + plane.C * Q.Z - plane.D * Q.W;
            x = sp * Q.X - sq * P.X; y = sp * Q.Y - sq * P.Y; z = sp * Q.Z - sq * P.Z; w = sp * Q.W - sq * P.W;
        }

        // where the segment P-Q crosses the line R-S (in the same plane), in the projection that drops axis
        [MethodImpl(JitHints.Optimize)]
        static void segments_exact(ExactPoint3 P, ExactPoint3 Q, ExactPoint3 R, ExactPoint3 S, int axis, out BigInteger x, out BigInteger y, out BigInteger z, out BigInteger w)
        {
            int i = (axis + 1) % 3, j = (axis + 2) % 3;
            BigInteger sp = ExactPoint3.Det3(R[i], R[j], R.W, S[i], S[j], S.W, P[i], P[j], P.W);
            BigInteger sq = ExactPoint3.Det3(R[i], R[j], R.W, S[i], S[j], S.W, Q[i], Q[j], Q.W);
            x = sp * Q.X - sq * P.X; y = sp * Q.Y - sq * P.Y; z = sp * Q.Z - sq * P.Z; w = sp * Q.W - sq * P.W;
        }

        // the point common to three planes (they must be independent)
        [MethodImpl(JitHints.Optimize)]
        static void planes_exact(Plane p1, Plane p2, Plane p3, out BigInteger x, out BigInteger y, out BigInteger z, out BigInteger w)
        {
            // Cramer: x = (d1 (n2 x n3) + d2 (n3 x n1) + d3 (n1 x n2)) / det(n1, n2, n3)
            BigInteger c23x = p2.B * p3.C - p2.C * p3.B, c23y = p2.C * p3.A - p2.A * p3.C, c23z = p2.A * p3.B - p2.B * p3.A;
            BigInteger c31x = p3.B * p1.C - p3.C * p1.B, c31y = p3.C * p1.A - p3.A * p1.C, c31z = p3.A * p1.B - p3.B * p1.A;
            BigInteger c12x = p1.B * p2.C - p1.C * p2.B, c12y = p1.C * p2.A - p1.A * p2.C, c12z = p1.A * p2.B - p1.B * p2.A;
            w = p1.A * c23x + p1.B * c23y + p1.C * c23z;
            if (w.IsZero)
                throw new InvalidOperationException("ExactMeshArrangement: planes are not independent");
            x = p1.D * c23x + p2.D * c31x + p3.D * c12x;
            y = p1.D * c23y + p2.D * c31y + p3.D * c12y;
            z = p1.D * c23z + p2.D * c31z + p3.D * c12z;
        }

        /// <summary> the point where the segment between the rational points p, q crosses the plane, as a rational point </summary>
        [MethodImpl(JitHints.Optimize)]
        public int EdgePlanePoint(int p, int q, Plane plane)
        {
            BigInteger x, y, z, w;
            edge_plane_exact(Exact(p), Exact(q), plane, out x, out y, out z, out w);
            return AddPoint(ExactPoint3.Create(x, y, z, w));
        }

        /// <summary> the point common to three planes (they must be independent), as a rational point </summary>
        [MethodImpl(JitHints.Optimize)]
        public int PlanesPoint(Plane p1, Plane p2, Plane p3)
        {
            BigInteger x, y, z, w;
            planes_exact(p1, p2, p3, out x, out y, out z, out w);
            return AddPoint(ExactPoint3.Create(x, y, z, w));
        }



        // ---- implicit points: constructions with their approximations ----

        /// <summary> where edge p-q of rational points crosses the plane (key); the ends are on opposite sides </summary>
        [MethodImpl(JitHints.Optimize)]
        internal int EdgePlanePointImplicit(int p, int q, int plane, KeyCache cache = null)
        {
            if (p > q) { int tmp = p; p = q; q = tmp; }
            plane = CanonicalPlane(plane);
            PointKey key = new PointKey(PointKind.EdgePlane, EdgeKey(p, q), plane, 0);
            int keyHash = 0;
            if (cache != null) {
                keyHash = key.Mixed();
                if (cache.TryGet(in key, keyHash, out int cached))
                    return cached;
            }
            double[] pa = Triangles[plane >> 2].PlaneApprox;
            int o = 4 * (plane & 3);
            Vector3d P = approx[p], Q = approx[q];
            double ep = approxErr[p], eq = approxErr[q];
            double esp, esq;
            double sp = plane_value(pa, o, P, ep, out esp), sq = plane_value(pa, o, Q, eq, out esq);
            double e;
            Vector3d a = segment_point(P, ep, Q, eq, sp, esp, sq, esq, out e);
            int id = add_implicit(key, a, e, cache != null, keyHash);
            if (cache != null)
                cache.Put(in key, keyHash, id);
            return id;
        }

        /// <summary> where the edges p-q and r-s of rational points cross (in one plane, projected by dropping axis) </summary>
        [MethodImpl(JitHints.Optimize)]
        internal int SegmentsPointImplicit(int p, int q, int r, int s, int axis, KeyCache cache = null)
        {
            long e1 = EdgeKey(p, q), e2 = EdgeKey(r, s);
            if (e1 > e2) { long tmp = e1; e1 = e2; e2 = tmp; }
            PointKey key = new PointKey(PointKind.Segments, e1, e2, axis);
            int keyHash = 0;
            if (cache != null) {
                keyHash = key.Mixed();
                if (cache.TryGet(in key, keyHash, out int cached))
                    return cached;
            }
            // the first edge is the parametrized one, the second defines the line
            p = (int)(e1 >> 32); q = (int)(e1 & 0xFFFFFFFF); r = (int)(e2 >> 32); s = (int)(e2 & 0xFFFFFFFF);
            int i = (axis + 1) % 3, j = (axis + 2) % 3;
            Vector3d P = approx[p], Q = approx[q], R = approx[r], S = approx[s];
            double ep = approxErr[p], eq = approxErr[q], er = MathUtil.MaxExact(approxErr[r], approxErr[s]);
            double esp, esq;
            double sp = orient2d_approx(R, S, P, i, j, MathUtil.MaxExact(er, ep), out esp);
            double sq = orient2d_approx(R, S, Q, i, j, MathUtil.MaxExact(er, eq), out esq);
            double e;
            Vector3d a = segment_point(P, ep, Q, eq, sp, esp, sq, esq, out e);
            int id = add_implicit(key, a, e, cache != null, keyHash);
            if (cache != null)
                cache.Put(in key, keyHash, id);
            return id;
        }

        /// <summary> the point common to three planes (keys) of different triangles </summary>
        [MethodImpl(JitHints.Optimize)]
        internal int PlanesPointImplicit(int k1, int k2, int k3, KeyCache cache = null)
        {
            k1 = CanonicalPlane(k1); k2 = CanonicalPlane(k2); k3 = CanonicalPlane(k3);
            if (k1 > k2) { int tmp = k1; k1 = k2; k2 = tmp; }
            if (k2 > k3) { int tmp = k2; k2 = k3; k3 = tmp; }
            if (k1 > k2) { int tmp = k1; k1 = k2; k2 = tmp; }
            PointKey key = new PointKey(PointKind.Planes, k1, k2, k3);
            int keyHash = 0;
            if (cache != null) {
                keyHash = key.Mixed();
                if (cache.TryGet(in key, keyHash, out int cached))
                    return cached;
            }
            double e;
            Vector3d a = planes_approx(k1, k2, k3, out e);
            int id = add_implicit(key, a, e, cache != null, keyHash);
            if (cache != null)
                cache.Put(in key, keyHash, id);
            return id;
        }

        /// <summary> input coordinates of a point, rounded to double (correctly: from the exact point) </summary>
        [MethodImpl(JitHints.Optimize)]
        public Vector3d PointToVector(int id)
        {
            PointKey key = keys[id];
            if (key.Kind == PointKind.Input)
                return inputCoords[id];
            int r = System.Threading.Volatile.Read(ref exactRef.Ref(id));
            return ToInputVector((r != 0) ? Exact(id) : compute_exact(key, false));
        }

        /// <summary> PointToVector of many points, in parallel </summary>
        [MethodImpl(JitHints.Optimize)]
        public Vector3d[] PointsToVectors(IList<int> ids)
        {
            var v = new Vector3d[ids.Count];
            gParallel.ForRange(ids.Count, (k) => v[k] = PointToVector(ids[k]));
            return v;
        }

        /// <summary> the exact point p (grid coordinates) in input coordinates </summary>
        [MethodImpl(JitHints.Optimize)]
        public ExactPoint3 ToInputExact(ExactPoint3 p)
        {
            BigInteger x = p.X + Center[0] * p.W, y = p.Y + Center[1] * p.W, z = p.Z + Center[2] * p.W, w = p.W;
            if (ScaleExp >= 0) {
                x <<= ScaleExp; y <<= ScaleExp; z <<= ScaleExp;
            } else {
                w <<= -ScaleExp;
            }
            return ExactPoint3.Create(x, y, z, w);
        }

        /// <summary> input coordinates of a grid point (rounded to double) </summary>
        [MethodImpl(JitHints.Optimize)]
        public Vector3d ToInputVector(ExactPoint3 p)
        {
            return new Vector3d(ExactPoint3.ToDouble(p.X + Center[0] * p.W, p.W, ScaleExp),
                ExactPoint3.ToDouble(p.Y + Center[1] * p.W, p.W, ScaleExp), ExactPoint3.ToDouble(p.Z + Center[2] * p.W, p.W, ScaleExp));
        }
    }
}
