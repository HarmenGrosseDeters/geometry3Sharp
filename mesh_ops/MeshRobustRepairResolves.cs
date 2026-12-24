using System;
using System.Collections.Generic;
using System.Security.Cryptography;
using g3;

namespace gs
{
    /// <summary>
    /// The exact resolves of one MeshRobustRepair.Apply(), kept so that none is computed twice (#3554): the attempts, and the two readings of the input, often come to the same mesh.
    /// A resolve depends on nothing but its mesh and its settings, so a kept one is what the computation would give, bit for bit. The mesh is compared by a hash (SHA-256) of all
    /// that the computation can read: ids, coordinates, triangles, edges and the order of the edges at each vertex. Not for several threads
    /// </summary>
    internal sealed class MeshRobustRepairResolves
    {
        /// <summary> what a resolve gives (Result null: none) </summary>
        internal struct Outcome
        {
            public DMesh3 Result;
            public ExactMeshBoolean.BooleanStatus Status;
            public MeshRoundingRepair Rounding;
            public int UsedSelfPairs;
            /// <summary> Rounding.Mesh is Result, the same object </summary>
            public bool RoundingHoldsResult;
            /// <summary> the key of the resolve (null: not one of the kept resolves) </summary>
            public string Key;
        }

        /// <summary> what the edits and checks after a resolve give </summary>
        internal struct Checked
        {
            public DMesh3 Result;
            public string Reason;
            public bool OnlyScale;
            /// <summary> the rounding repair after the separation of touching vertices (null: none) </summary>
            public MeshRoundingRepair Separated;
            public Index2i? Edits;
            /// <summary> self-intersecting triangle pairs of Result (-1: not counted) </summary>
            public int SelfIntersections;
            /// <summary> the mesh of the resolve's rounding after the edits (the edits are made in it where it is the resolve's result); null: unchanged by them </summary>
            public DMesh3 Rounded;
        }

        /// <summary> what a refused resolve reports </summary>
        internal struct Refusal
        {
            public string Reason;
            public int Rounds, SelfPairs;
            public List<int> SelfIntersections;
            public List<Index2i> Edits;
        }

        readonly Dictionary<string, Outcome> kept = new Dictionary<string, Outcome>();
        readonly Dictionary<string, Checked> checkedResults = new Dictionary<string, Checked>();
        /// <summary> resolves whose edits and checks were there </summary>
        internal int CheckedHits { get; private set; }
        /// <summary> resolves asked for, and those that were there </summary>
        internal int Asked { get; private set; }
        internal int Hits { get; private set; }
        /// <summary> resolves for the input as given that were refused, by all that the refusal depends on (MeshRobustRepair.oriented_as_given) </summary>
        internal readonly Dictionary<string, Refusal> Refused = new Dictionary<string, Refusal>();
        /// <summary> refused results that were not judged again, as the same mesh had been judged before (accept_as_given) </summary>
        internal int RepeatedResults;

        /// <summary> the outcome of resolve, the union of mesh alone: a kept one (its Result a copy, which the caller may change), or computed now </summary>
        internal Outcome Compute(DMesh3 mesh, ExactMeshBoolean resolve)
        {
            string key = Key(mesh, resolve);
            ++Asked;
            if (kept.TryGetValue(key, out Outcome o)) {
                ++Hits;
                o.Result = o.Result == null ? null : new DMesh3(o.Result);
                // (the rounding's mesh is the result, which the caller edits: the copy here, as for a resolve computed now)
                if (o.RoundingHoldsResult)
                    o.Rounding = o.Rounding.WithMesh(o.Result);
                o.Key = key;
                return o;
            }
            o = Run(resolve);
            o.RoundingHoldsResult = o.Result != null && o.Rounding != null && ReferenceEquals(o.Rounding.Mesh, o.Result);
            Outcome copy = o;
            copy.Result = o.Result == null ? null : new DMesh3(o.Result);
            kept[key] = copy;
            o.Key = key;
            return o;
        }

        internal static Outcome Run(ExactMeshBoolean resolve)
        {
            DMesh3 result = resolve.Compute() ? resolve.Result : null;
            return new Outcome { Result = result, Status = resolve.Status, Rounding = resolve.Rounding, UsedSelfPairs = resolve.ArrangementUsedPrecomputedSelfPairs };
        }

        /// <summary> all that the edits and checks after a resolve depend on and that changes within an Apply(): the resolve (its Key) and the settings </summary>
        internal static string CheckedKey(string resolve, bool largestScale, bool shareRaised, double share, bool selfIntersections, double separate, bool cache)
        {
            return resolve + (largestScale ? "r" : "") + (shareRaised ? "p" : "") + (selfIntersections ? "s" : "") + (cache ? "c" : "")
                + BitConverter.DoubleToInt64Bits(share) + " " + BitConverter.DoubleToInt64Bits(separate);
        }

        /// <summary> a kept outcome of the edits and checks (its Result a copy, which the caller may change) </summary>
        internal bool TryChecked(string key, out Checked c)
        {
            if (!checkedResults.TryGetValue(key, out c))
                return false;
            ++CheckedHits;
            c = Copy(c);
            return true;
        }

        internal void KeepChecked(string key, Checked c)
        {
            checkedResults[key] = Copy(c);
        }

        static Checked Copy(Checked c)
        {
            // (the three can be one object or several: their copies are too)
            DMesh3 result = c.Result == null ? null : new DMesh3(c.Result);
            DMesh3 rounded = c.Rounded == null ? null : ReferenceEquals(c.Rounded, c.Result) ? result : new DMesh3(c.Rounded);
            if (c.Separated != null) {
                DMesh3 m = c.Separated.Mesh;
                c.Separated = c.Separated.WithMesh(ReferenceEquals(m, c.Result) ? result : ReferenceEquals(m, c.Rounded) ? rounded : new DMesh3(m));
            }
            c.Result = result;
            c.Rounded = rounded;
            return c;
        }

        /// <summary>
        /// all that the checks of a resolve for the input as given depend on and that changes within an Apply(): the mesh with the settings and the input as given (both as Key), and how the checks are set:
        /// relative to the largest component, with a raised share of the parts, the share, whether lost parts are looked for, and in which reading
        /// </summary>
        internal static string RefusalKey(string mesh, string given, bool largestScale, bool shareRaised, double share, bool lostParts, bool fullReading)
        {
            return mesh + given + (largestScale ? "r" : "") + (shareRaised ? "p" : "") + BitConverter.DoubleToInt64Bits(share) + (lostParts ? fullReading ? "fl" : "l" : "");
        }

        /// <summary> the settings that MeshRobustRepair sets, and the mesh </summary>
        internal static string Key(DMesh3 mesh, ExactMeshBoolean r = null)
        {
            using (IncrementalHash hash = IncrementalHash.CreateHash(HashAlgorithmName.SHA256)) {
                var buffer = new long[1 << 12];
                var bytes = new byte[8 * buffer.Length];
                int n = 0;
                Action flush = () => {
                    Buffer.BlockCopy(buffer, 0, bytes, 0, 8 * n);
                    hash.AppendData(bytes, 0, 8 * n);
                    n = 0;
                };
                Action<long> add = (v) => {
                    buffer[n++] = v;
                    if (n == buffer.Length) flush();
                };
                Action<double> number = (v) => add(BitConverter.DoubleToInt64Bits(v));
                if (r != null) {
                    Action<bool?> flag = (v) => add(v == null ? -1 : v.Value ? 1 : 0);
                    flag(r.SafeRounding); flag(r.StrictRounding); flag(r.RoundingConflictSearch); flag(r.AllowOpenMeshes); flag(r.PrecomputedSelfPairs != null);
                    number(r.RoundingMaxDisplacement); number(r.RoundingUlpFactor); number(r.RoundingAbsoluteTolerance);
                    add(r.RoundingMaxPairTests); number(r.RoundingPairTestsDefectScale); number(r.RoundingPairTestsMaxGrowth);
                }
                add(mesh.MaxVertexID); add(mesh.MaxTriangleID); add(mesh.MaxEdgeID);
                foreach (int v in mesh.VertexIndices()) {
                    Vector3d p = mesh.GetVertex(v);
                    add(v); number(p.x); number(p.y); number(p.z);
                    foreach (int e in mesh.VtxEdgesItr(v)) add(e);
                }
                foreach (int t in mesh.TriangleIndices()) {
                    Index3i a = mesh.GetTriangle(t), e = mesh.GetTriEdges(t);
                    add(t); add(a.a); add(a.b); add(a.c); add(e.a); add(e.b); add(e.c);
                }
                foreach (int e in mesh.EdgeIndices()) {
                    Index4i a = mesh.GetEdge(e);
                    add(e); add(a.a); add(a.b); add(a.c); add(a.d);
                }
                flush();
                return Convert.ToBase64String(hash.GetHashAndReset());
            }
        }
    }
}
