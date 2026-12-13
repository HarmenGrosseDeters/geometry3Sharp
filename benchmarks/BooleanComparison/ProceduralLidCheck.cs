// Procedural pair with a known tiny intersection (audit of the output-sensitive spike): two unit spheres, the second moved so
// that only a small cap overlaps. Reports the full boolean time and the proxy with and without lids; computed once per process.
using System;
using System.Collections.Generic;
using System.Diagnostics;
using g3;
using gs;

static class ProceduralLidCheck
{
    static Dictionary<string, object> cached;

    public static Dictionary<string, object> Get(bool safe)
    {
        if (cached != null) return cached;
        var res = new Dictionary<string, object>();
        try {
            DMesh3 a = new Sphere3Generator_NormalizedCube { Radius = 1.0, EdgeVertices = 120 }.Generate().MakeDMesh();
            DMesh3 b = new Sphere3Generator_NormalizedCube { Radius = 1.0, EdgeVertices = 130 }.Generate().MakeDMesh();
            MeshTransforms.Translate(b, 1.97, 0.013, 0.007);
            res["tris"] = a.TriangleCount + b.TriangleCount;
            var full = new List<double>();
            for (int r = 0; r < 3; ++r) {
                var sw = Stopwatch.StartNew();
                var bo = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Union) { AllowOpenMeshes = true, SafeRounding = safe };
                bool ok = bo.Compute();
                full.Add(sw.Elapsed.TotalMilliseconds); res["full_ok"] = ok;
            }
            full.Sort(); res["ms_full"] = Math.Round(full[1], 1);
            res["lid"] = OutputSensitiveProxy.Run(a, b, ExactMeshBoolean.Operations.Union, safe, 3, 3, true);
            res["nolid"] = OutputSensitiveProxy.Run(a, b, ExactMeshBoolean.Operations.Union, safe, 3, 3, false);
        } catch (Exception e) { res["error"] = e.GetType().Name + ": " + e.Message; }
        cached = res;
        return res;
    }
}
