using System;
using System.Collections.Generic;
using System.Diagnostics;
using g3;

// TEMPORARY profile (#2229, not for master): wall time per stage of a Remesher run, and per ProcessEdge result.
class ProfileRemesher : Remesher
{
    public long TOps, TSmooth, TProject, TPass;
    public Dictionary<string, long> ByResult = new Dictionary<string, long>();
    public Dictionary<string, long> CountByResult = new Dictionary<string, long>();
    long t0;
    public ProfileRemesher(DMesh3 m) : base(m) { }
    protected override ProcessResult ProcessEdge(int edgeID)
    {
        long s = Stopwatch.GetTimestamp();
        ProcessResult r = base.ProcessEdge(edgeID);
        long d = Stopwatch.GetTimestamp() - s;
        string k = r.ToString();
        ByResult[k] = (ByResult.TryGetValue(k, out long v) ? v : 0) + d;
        CountByResult[k] = (CountByResult.TryGetValue(k, out long c) ? c : 0) + 1;
        TOps += d;
        return r;
    }
    protected override void begin_smooth() { t0 = Stopwatch.GetTimestamp(); }
    protected override void end_smooth() { TSmooth += Stopwatch.GetTimestamp() - t0; }
    protected override void begin_project() { t0 = Stopwatch.GetTimestamp(); }
    protected override void end_project() { TProject += Stopwatch.GetTimestamp() - t0; }
}
