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
                return o;
            }
            o = Run(resolve);
            o.RoundingHoldsResult = o.Result != null && o.Rounding != null && ReferenceEquals(o.Rounding.Mesh, o.Result);
            Outcome copy = o;
            copy.Result = o.Result == null ? null : new DMesh3(o.Result);
            kept[key] = copy;
            return o;
        }

        readonly Dictionary<string, MeshRoundingRepair> rounded = new Dictionary<string, MeshRoundingRepair>();
        /// <summary> roundings of a separated result asked for, and those that were there </summary>
        internal int RoundingsAsked { get; private set; }
        internal int RoundingHits { get; private set; }

        /// <summary>
        /// rounding applied to its mesh: run now, or a kept one of the same mesh copied into it (others hold that mesh too, eg the rounding before). separated: the vertices that its CleanUntouchedVertexF says no for
        /// (null if it has none). The other settings are those of MeshRobustRepair
        /// </summary>
        internal MeshRoundingRepair Round(MeshRoundingRepair rounding, List<int> separated)
        {
            string key = Key(rounding.Mesh, null, rounding, separated);
            ++RoundingsAsked;
            if (rounded.TryGetValue(key, out MeshRoundingRepair done)) {
                ++RoundingHits;
                if (done.Mesh != null)
                    rounding.Mesh.Copy(done.Mesh);
                return done.WithMesh(rounding.Mesh);
            }
            int stamp = rounding.Mesh.Timestamp;
            rounding.Apply();
            // (a mesh that was not changed is that of the question)
            rounded[key] = rounding.WithMesh(rounding.Mesh.Timestamp == stamp ? null : new DMesh3(rounding.Mesh));
            return rounding;
        }

        // the closed walls and bodies of the hollow spaces (MeshRobustRepairHollows), by the wall as the file has it; null: it cannot be closed
        readonly Dictionary<string, DMesh3> closed = new Dictionary<string, DMesh3>();
        internal int WallsAsked { get; private set; }
        internal int WallHits { get; private set; }

        /// <summary> repair(wall, ofAWall): a copy of a kept one, or computed now. The repair may change wall. One that was cancelled is not kept </summary>
        internal DMesh3 Closed(DMesh3 wall, bool ofAWall, Func<bool> cancelF, Func<DMesh3, Func<bool>, bool, DMesh3> repair)
        {
            string key = Key(wall) + (ofAWall ? "w" : "");
            ++WallsAsked;
            if (closed.TryGetValue(key, out DMesh3 done)) {
                ++WallHits;
                return done == null ? null : new DMesh3(done);
            }
            done = repair(wall, cancelF, ofAWall);
            if (cancelF() == false)
                closed[key] = done == null ? null : new DMesh3(done);
            return done;
        }

        // results with the walls of their hollow spaces put back, by all that this depends on; null: none fits
        readonly Dictionary<string, DMesh3> withWalls = new Dictionary<string, DMesh3>();
        internal int PutBackHits { get; private set; }
        /// <summary> are they kept (each is one more mesh in memory)? </summary>
        internal bool KeepsPutBack;

        /// <summary> putBack(): a copy of a kept one for the same meshes (the reading of the input, the input, the result), or computed now. One that was cancelled is not kept </summary>
        internal DMesh3 PutBack(DMesh3[] meshes, bool checkSelfIntersections, bool ofAWall, Func<bool> cancelF, Func<DMesh3> putBack)
        {
            string key = (checkSelfIntersections ? "s" : "") + (ofAWall ? "w" : "");
            foreach (DMesh3 m in meshes)
                key += " " + Key(m);
            if (withWalls.TryGetValue(key, out DMesh3 done)) {
                ++PutBackHits;
                return done == null ? null : new DMesh3(done);
            }
            done = putBack();
            if (cancelF() == false)
                withWalls[key] = done == null ? null : new DMesh3(done);
            return done;
        }

        internal static Outcome Run(ExactMeshBoolean resolve)
        {
            DMesh3 result = resolve.Compute() ? resolve.Result : null;
            return new Outcome { Result = result, Status = resolve.Status, Rounding = resolve.Rounding, UsedSelfPairs = resolve.ArrangementUsedPrecomputedSelfPairs };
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
        internal static string Key(DMesh3 mesh, ExactMeshBoolean r = null, MeshRoundingRepair rounding = null, List<int> separated = null)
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
                    flag(r.SafeRounding); flag(r.StrictRounding); flag(r.RoundingConflictSearch); flag(r.RoundingLeftoverCure); flag(r.AllowOpenMeshes); flag(r.PrecomputedSelfPairs != null);
                    number(r.RoundingMaxDisplacement); number(r.RoundingUlpFactor); number(r.RoundingAbsoluteTolerance);
                    add(r.MaxPieces); add(r.RoundingMaxPairTests); add(r.RoundingLeftoverCureMaxPairTests); number(r.RoundingPairTestsDefectScale); number(r.RoundingPairTestsMaxGrowth);
                }
                if (rounding != null) {
                    number(rounding.MaxDisplacement); number(rounding.UlpFactor); number(rounding.AbsoluteTolerance);
                    add(rounding.MaxPairTests); number(rounding.PairTestsDefectScale); number(rounding.PairTestsMaxGrowth);
                    add(separated == null ? -1 : separated.Count);
                    foreach (int v in separated ?? new List<int>()) add(v);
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
