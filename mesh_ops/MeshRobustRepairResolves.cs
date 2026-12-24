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

        readonly Dictionary<string, DMesh3> walls = new Dictionary<string, DMesh3>();
        readonly HashSet<string> refusedWalls = new HashSet<string>();
        /// <summary> repairs of walls of hollow spaces asked for, and those that were there </summary>
        internal int WallsAsked { get; private set; }
        internal int WallsKept { get; private set; }

        /// <summary>
        /// what repair makes of part, a triangle soup (null: refused): a kept one for the same triangles in the same order (a copy, which the caller may change), a kept refusal for them in any order, or computed now.
        /// ofAWall: the setting that changes within an Apply()
        /// </summary>
        internal DMesh3 Wall(DMesh3 part, bool ofAWall, Func<bool> cancelF, Func<DMesh3> repair)
        {
            if (MeshRobustRepair.DisableApplyCacheOnThisThread)
                return repair();
            string kind = ofAWall ? "w" : "", key = kind + Key(part), set = kind + SetKey(part);
            ++WallsAsked;
            if (refusedWalls.Contains(set)) {
                ++WallsKept;
                return null;
            }
            if (walls.TryGetValue(key, out DMesh3 known)) {
                ++WallsKept;
                return new DMesh3(known);
            }
            DMesh3 made = repair();
            if (made != null)
                walls[key] = new DMesh3(made);
            else if (cancelF() == false)        // (a cancelled one says nothing)
                refusedWalls.Add(set);
            return made;
        }

        /// <summary> the triangles of mesh by their coordinates, with their direction, in any order </summary>
        internal static string SetKey(DMesh3 mesh)
        {
            var corners = new List<(Vector3d a, Vector3d b, Vector3d c)>(mesh.TriangleCount);
            foreach (int t in mesh.TriangleIndices()) {
                Index3i tv = mesh.GetTriangle(t);
                Vector3d a = mesh.GetVertex(tv.a), b = mesh.GetVertex(tv.b), c = mesh.GetVertex(tv.c);
                // (from its smallest corner on)
                corners.Add(compare(a, b) <= 0 && compare(a, c) <= 0 ? (a, b, c) : compare(b, c) <= 0 ? (b, c, a) : (c, a, b));
            }
            corners.Sort((x, y) => {
                int d = compare(x.a, y.a);
                if (d == 0) d = compare(x.b, y.b);
                return d != 0 ? d : compare(x.c, y.c);
            });
            var soup = new DMesh3();
            foreach ((Vector3d a, Vector3d b, Vector3d c) in corners)
                soup.AppendTriangle(soup.AppendVertex(a), soup.AppendVertex(b), soup.AppendVertex(c));
            return Key(soup);
        }
        static int compare(Vector3d a, Vector3d b)
        {
            int c = a.x.CompareTo(b.x);
            if (c == 0) c = a.y.CompareTo(b.y);
            return c != 0 ? c : a.z.CompareTo(b.z);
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
