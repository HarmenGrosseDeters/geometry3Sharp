using System.Diagnostics;

namespace PrintPrep.Core.Reporting;

/// <summary>Peak resident memory of the process since the last reset (Linux: VmHWM, reset through /proc/self/clear_refs).</summary>
public static class PeakMemory
{
    /// <summary>False if the system has no reset; the peak then covers all models since the start of the process.</summary>
    public static bool Reset()
    {
        GC.Collect();   // the garbage of the previous model is not this model's memory
        try { File.WriteAllText("/proc/self/clear_refs", "5"); return true; }
        catch (Exception e) when (e is IOException or UnauthorizedAccessException) { return false; }
    }

    public static double Megabytes()
    {
        using var p = Process.GetCurrentProcess();
        return p.PeakWorkingSet64 / 1048576.0;
    }
}
