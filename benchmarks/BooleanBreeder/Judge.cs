using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Reflection;
using System.Threading;
using g3;
using geometry3Sharp.Tests;

namespace BooleanBreeder
{
    /// <summary> what a scene did: the verdict and the telemetry the fitness and the archive cells are made of </summary>
    public sealed class Outcome
    {
        public string Wrong;          // null: nothing wrong
        public bool Ran, NotClean;
        public double InvertedUlps;     // thickness of the thickest inside-out part, in units in the last place
        public int Removed, Booleans, Triangles, Defects, Edits, Kinds, Contacts, PartJumpsRefused, ContactOrderMoves, CrossedLeft;
        public double Drift, Milliseconds, Slowest;
    }

    public static class Judge
    {
        static readonly ExactMeshBoolean.Operations[] Ops = { ExactMeshBoolean.Operations.Union, ExactMeshBoolean.Operations.Difference, ExactMeshBoolean.Operations.Intersection };
        const int TimeLimitMs = 60000;

        static int Counter(object o, string name)
        {
            // by reflection: the canary library does not have the counters of later fixes
            FieldInfo f = o.GetType().GetField(name, BindingFlags.Instance | BindingFlags.Public | BindingFlags.NonPublic);
            return f == null ? 0 : (int)f.GetValue(o);
        }

        public static Outcome Run(DMesh3[] solids, int op, bool chain)
        {
            var o = new Outcome();
            var clock = Stopwatch.StartNew();
            try {
                if (chain && solids.Length > 2) {
                    DMesh3 current = solids[0];
                    for (int i = 1; i < solids.Length && o.Wrong == null; ++i) {
                        current = Step(new[] { current, solids[i] }, Ops[i % 2 == 0 ? (op + 1) % 3 : op], o);
                        if (current == null || current.TriangleCount == 0) break;
                    }
                } else
                    Step(solids, Ops[op], o);
            } catch (OperationCanceledException) {
                o.Wrong = "timeout";
            } catch (Exception e) {
                o.Wrong = "exception " + e.GetType().Name + " " + e.StackTrace?.Split('\n')[0].Trim();
            }
            o.Milliseconds = clock.Elapsed.TotalMilliseconds;
            return o;
        }

        static ExactMeshBoolean Make(DMesh3[] solids, ExactMeshBoolean.Operations op)
        {
            var copies = solids.Select(m => new DMesh3(m)).ToList();
            return copies.Count == 2 ? new ExactMeshBoolean(copies[0], copies[1], op) : new ExactMeshBoolean(copies, op);
        }

        // the rounded result of a clean step, else null
        static DMesh3 Step(DMesh3[] solids, ExactMeshBoolean.Operations op, Outcome o)
        {
            using var limit = new CancellationTokenSource(TimeLimitMs);
            ExactMeshBoolean b = Make(solids, op);
            b.Cancellation = limit.Token;
            var clock = Stopwatch.StartNew();
            bool ok = b.Compute();
            o.Slowest = Math.Max(o.Slowest, clock.Elapsed.TotalMilliseconds);
            limit.Token.ThrowIfCancellationRequested();
            if (!ok || b.Result == null) return null;
            o.Ran = true;
            o.Booleans++;
            o.Triangles += b.Result.TriangleCount + solids.Sum(m => m.TriangleCount);
            o.Contacts += b.Contacts;
            MeshRoundingRepair rr = b.Rounding;
            if (rr != null) {
                o.Defects += rr.InitialIntersections + rr.InitialDegenerate + rr.InitialFalseContacts;
                int[] edits = { rr.Collapses, rr.Flips, rr.Moves, rr.Zips + rr.StripZips, rr.PositionSearchMoves + rr.JointMoves + rr.ConflictMoves, rr.RemovedComponents + rr.VertexRemovals };
                o.Edits += edits.Sum();
                for (int i = 0; i < edits.Length; ++i) if (edits[i] > 0) o.Kinds |= 1 << i;
                if (rr.MaxLength > 0) o.Drift = Math.Max(o.Drift, Math.Min(1, rr.MaxDrift / rr.MaxLength));
                o.PartJumpsRefused += Counter(rr, "PartJumpsRefused");
                o.ContactOrderMoves += Counter(rr, "ContactOrderMoves");
                o.CrossedLeft += Counter(rr, "RemainingCrossedContacts");
            }
            if (!b.RoundingClean) { o.NotClean = true; return null; }
            if (b.Result.TriangleCount == 0) return b.Result;
            o.Removed = rr == null ? 0 : rr.RemovedComponents;
            o.Wrong = Check(b.Result, limit.Token);
            if (o.Wrong != null) {
                var parts = new MeshConnectedComponents(b.Result); parts.FindConnectedT();
                foreach (var c in parts.Components) {
                    Vector3d at = b.Result.GetTriCentroid(c.Indices[0]); double six = 0, area = 0, largest = 0;
                    foreach (int t in c.Indices) {
                        Index3i f = b.Result.GetTriangle(t);
                        Vector3d x = b.Result.GetVertex(f.a), y = b.Result.GetVertex(f.b), z = b.Result.GetVertex(f.c);
                        six += (x - at).Dot((y - at).Cross(z - at)); area += b.Result.GetTriArea(t);
                        largest = Math.Max(largest, Math.Max(x.MaxAbs, Math.Max(y.MaxAbs, z.MaxAbs)));
                    }
                    if (six < 0 && area > 0) o.InvertedUlps = Math.Max(o.InvertedUlps, -six / 3 / area / (Math.BitIncrement(largest) - largest));
                }
            }
            return o.Wrong == null ? b.Result : null;
        }

        /// <summary> null if the mesh is closed and is its own union in exact arithmetic (no overlap, nothing inside out) </summary>
        public static string Check(DMesh3 mesh, CancellationToken cancel)
        {
            if (!mesh.IsClosed()) return "open result";
            var u = new ExactMeshBoolean(new DMesh3(mesh), new DMesh3(mesh), ExactMeshBoolean.Operations.Union) { SafeRounding = false, ComputeExactVertices = true, Cancellation = cancel };
            if (!u.Compute() || u.Result == null) { cancel.ThrowIfCancellationRequested(); return "self union " + u.Status; }
            SurfaceFingerprint mine = SurfaceFingerprint.Of(mesh), its = SurfaceFingerprint.Of(u.Result, u.ResultExactVertices);
            SurfaceFingerprint d = mine.Minus(its);
            return d.IsEmpty ? null : FormattableString.Invariant($"not its own union: {d.Planes.Count} planes, volume {mine.Volume() - its.Volume():G3} of {mine.Volume():G3} [{gs.MeshRobustRepair.NotCleanReason(mesh)}]");
        }
    }
}
