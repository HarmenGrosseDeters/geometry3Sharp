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
        public bool Ran, NotClean, KnownSliver;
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
                // (without the " in <path>" of the frame: logs carry no local paths)
                o.Wrong = "exception " + e.GetType().Name + " " + e.StackTrace?.Split('\n')[0].Split(" in ")[0].Trim();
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
                o.Removed += rr.RemovedComponents;
            }
            if (!b.RoundingClean) { o.NotClean = true; return null; }
            // is it the right solid? the check below only asks whether it is a proper one
            ExactMeshBoolean unrounded = Make(solids, op);
            unrounded.SafeRounding = false;
            unrounded.ComputeExactVertices = true;
            unrounded.Cancellation = limit.Token;
            if (unrounded.Compute() && unrounded.Result != null) o.Wrong = CheckVolume(b.Result, unrounded.Result, unrounded.ResultExactVertices, rr?.MaxLength ?? 0);
            limit.Token.ThrowIfCancellationRequested();
            if (b.Result.TriangleCount == 0) return o.Wrong == null ? b.Result : null;
            o.Wrong ??= Check(b.Result, limit.Token);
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
                o.KnownSliver = o.Wrong.StartsWith("not its own union") && WrongWithoutSlivers(b.Result, limit.Token) == null;
            }
            return o.Wrong == null ? b.Result : null;
        }

        /// <summary> the check on the mesh without its inside-out parts thinner than one unit in the last place, which
        /// RoundingClean documents as a limit </summary>
        public static string WrongWithoutSlivers(DMesh3 mesh, CancellationToken cancel)
        {
            var rest = new DMesh3(mesh);
            var parts = new MeshConnectedComponents(mesh); parts.FindConnectedT();
            bool removed = false;
            foreach (var c in parts.Components) {
                Vector3d at = mesh.GetTriCentroid(c.Indices[0]); double six = 0, area = 0, largest = 0;
                foreach (int t in c.Indices) {
                    Index3i f = mesh.GetTriangle(t);
                    Vector3d x = mesh.GetVertex(f.a), y = mesh.GetVertex(f.b), z = mesh.GetVertex(f.c);
                    six += (x - at).Dot((y - at).Cross(z - at)); area += mesh.GetTriArea(t);
                    largest = Math.Max(largest, Math.Max(x.MaxAbs, Math.Max(y.MaxAbs, z.MaxAbs)));
                }
                if (six < 0 && -six / 3 < area * (Math.BitIncrement(largest) - largest)) {
                    removed = true;
                    foreach (int t in c.Indices) rest.RemoveTriangle(t);
                }
            }
            if (!removed) return Check(mesh, cancel);
            return rest.TriangleCount == 0 ? null : Check(rest, cancel);
        }

        /// <summary> null if the volume of the rounded result is that of the exact one, within what the repair may move the
        /// surface (length) times the area. A lost or added part of less volume than that goes unnoticed </summary>
        public static string CheckVolume(DMesh3 rounded, DMesh3 exact, ExactPoint3[] vertices, double length)
        {
            double area = 0, kept = 0, largest = 0;
            foreach (int t in exact.TriangleIndices()) area += exact.GetTriArea(t);
            foreach (int t in rounded.TriangleIndices()) kept += rounded.GetTriArea(t);
            foreach (int v in exact.VertexIndices()) largest = Math.Max(largest, exact.GetVertex(v).MaxAbs);
            double got = Volume(rounded, null), want = Volume(exact, vertices);
            // (the cube: slivers whose doubles have no area)
            double h = Math.Max(length, 256 * (Math.BitIncrement(largest) - largest));
            double limit = 2 * Math.Max(area, kept) * h + h * h * h;
            return Math.Abs(got - want) <= limit ? null : FormattableString.Invariant($"volume {got:G6}, exact {want:G6}, allowed difference {limit:G3}");
        }

        static double Volume(DMesh3 m, ExactPoint3[] exact)
        {
            Rat six = Rat.Zero;
            foreach (int t in m.TriangleIndices()) {
                Index3i f = m.GetTriangle(t);
                Rat[] a = exact == null ? SurfaceFingerprint.Exact(m.GetVertex(f.a)) : SurfaceFingerprint.Exact(exact[f.a]),
                    b = exact == null ? SurfaceFingerprint.Exact(m.GetVertex(f.b)) : SurfaceFingerprint.Exact(exact[f.b]),
                    c = exact == null ? SurfaceFingerprint.Exact(m.GetVertex(f.c)) : SurfaceFingerprint.Exact(exact[f.c]);
                six += a[0] * (b[1] * c[2] - b[2] * c[1]) - a[1] * (b[0] * c[2] - b[2] * c[0]) + a[2] * (b[0] * c[1] - b[1] * c[0]);
            }
            return six.ToDouble() / 6;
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
