// Run branch, never merge: PipeTimes <name> <options: default|refusal> <A.off> <B.off>: the three operations as a user calls them, one line each
using System;
using System.Diagnostics;
using System.Linq;
using g3;
using gs;

static class Program
{
    static DMesh3 Box(double at) { var m = new TrivialBox3Generator().Generate().MakeDMesh(); MeshTransforms.Translate(m, at, 0.7 * at, 0.3 * at); return m; }

    static SolidBooleanPipeline Make(DMesh3 a, DMesh3 b, ExactMeshBoolean.Operations op, string options)
    {
        var p = new SolidBooleanPipeline(a, b, op);
        if (options == "refusal") {
            p.RepairOnRefusal = true; p.RepairOnRefusalNewSurface = false; p.RepairOnRefusalRefuseNotConfirmed = true;
        }
        return p;
    }

    static int Main(string[] a)
    {
        var ops = new[] { ExactMeshBoolean.Operations.Union, ExactMeshBoolean.Operations.Intersection, ExactMeshBoolean.Operations.Difference };
        DMesh3 holed = Box(0.3); holed.RemoveTriangle(3);
        foreach (var op in ops) Make(Box(0), holed, op, options: a[1]).Compute();      // (the JIT is not part of the times)
        DMesh3 A = StandardMeshReader.ReadMesh(a[2]), B = StandardMeshReader.ReadMesh(a[3]);
        foreach (var op in ops) {
            var sw = Stopwatch.StartNew();
            var cpu = Process.GetCurrentProcess().TotalProcessorTime;
            var p = Make(A, B, op, a[1]);
            bool ok = false; string status;
            try { ok = p.Compute(); status = p.Status.ToString(); } catch (Exception e) { status = e.GetType().Name; }
            long ms = sw.ElapsedMilliseconds;
            double c = (Process.GetCurrentProcess().TotalProcessorTime - cpu).TotalMilliseconds;
            ulong h = 14695981039346656037UL;
            if (ok && p.Result != null) {
                foreach (Vector3d v in p.Result.Vertices()) foreach (double x in new[] { v.x, v.y, v.z }) h = (h ^ (ulong)BitConverter.DoubleToInt64Bits(x)) * 1099511628211UL;
                foreach (Index3i t in p.Result.Triangles()) foreach (int x in new[] { t.a, t.b, t.c }) h = (h ^ (ulong)x) * 1099511628211UL;
            }
            Console.WriteLine("time| " + a[0] + " " + op + " " + (ok ? "ok" : "refused") + " " + status + " ms " + ms + " cpu " + c.ToString("F0") + " repair " + p.Report.RepairMilliseconds + " boolean " + p.Report.BooleanMilliseconds + " hash " + (ok ? h.ToString("x") : "-"));
        }
        return 0;
    }
}
