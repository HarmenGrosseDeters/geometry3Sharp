// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
// Part B (#4351): EventPipe 1 kHz CPU & allocation/GC profiler + interleaved DVector prototype benchmark harness.
// Modifies zero library code; loads BaselineWorker, BlocksWorker, and SingleWorker via isolated AssemblyLoadContexts
// and isolated child processes.
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Diagnostics.Tracing;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Reflection;
using System.Runtime.Loader;
using System.Threading;
using System.Threading.Tasks;
using Microsoft.Diagnostics.NETCore.Client;
using Microsoft.Diagnostics.Tracing;
using Microsoft.Diagnostics.Tracing.Etlx;
using Microsoft.Diagnostics.Tracing.Parsers;

static class Program
{
    static readonly CultureInfo Inv = CultureInfo.InvariantCulture;
    static readonly string[] AllFeatures = { "repair", "boolean", "offset", "remesh", "reduce" };

    sealed class WorkerLoadContext : AssemblyLoadContext
    {
        readonly string baseDir;
        public WorkerLoadContext(string name, string workerDllPath) : base(name, isCollectible: false)
        {
            baseDir = Path.GetDirectoryName(Path.GetFullPath(workerDllPath));
        }

        protected override Assembly Load(AssemblyName assemblyName)
        {
            string candidate = Path.Combine(baseDir, assemblyName.Name + ".dll");
            if (File.Exists(candidate))
                return LoadFromAssemblyPath(candidate);
            return null;
        }
    }

    sealed class WorkerHandle
    {
        public string Name;
        public string DllPath;
        readonly WorkerLoadContext alc;
        readonly Type entryType;
        readonly MethodInfo mEdgeCheck, mPrepare, mRunTimed, mMeshBuild, mClearCache;

        public WorkerHandle(string name, string dllPath)
        {
            Name = name;
            DllPath = Path.GetFullPath(dllPath);
            alc = new WorkerLoadContext(name, DllPath);
            Assembly asm = alc.LoadFromAssemblyPath(DllPath);
            entryType = asm.GetType("WorkerEntry", throwOnError: true);
            mEdgeCheck = entryType.GetMethod("RunEdgeCheck", BindingFlags.Public | BindingFlags.Static);
            mPrepare = entryType.GetMethod("Prepare", BindingFlags.Public | BindingFlags.Static);
            mRunTimed = entryType.GetMethod("RunTimedOnce", BindingFlags.Public | BindingFlags.Static);
            mMeshBuild = entryType.GetMethod("RunMeshBuildBreakdown", BindingFlags.Public | BindingFlags.Static);
            mClearCache = entryType.GetMethod("ClearCache", BindingFlags.Public | BindingFlags.Static);
        }

        public string RunEdgeCheck() => (string)mEdgeCheck.Invoke(null, null);
        public void Prepare(string feature, string meshPath) => mPrepare.Invoke(null, new object[] { feature, meshPath });
        public void ClearCache() => mClearCache.Invoke(null, null);

        public TimedRun RunTimedOnce(string feature, string meshPath)
        {
            string raw = (string)mRunTimed.Invoke(null, new object[] { feature, meshPath });
            string[] p = raw.Split('|');
            return new TimedRun {
                Ms = double.Parse(p[0], Inv),
                AllocBytes = long.Parse(p[1], Inv),
                GcPauseMs = double.Parse(p[2], Inv),
                G0 = int.Parse(p[3], Inv),
                G1 = int.Parse(p[4], Inv),
                G2 = int.Parse(p[5], Inv),
                Digest = p[6],
                Status = p[7],
                Metric = long.Parse(p[8], Inv),
            };
        }

        public BuildRun RunMeshBuildBreakdown(string meshPath)
        {
            string raw = (string)mMeshBuild.Invoke(null, new object[] { meshPath });
            string[] p = raw.Split('|');
            return new BuildRun {
                AppendMs = double.Parse(p[0], Inv),
                CopyMs = double.Parse(p[1], Inv),
                CompactMs = double.Parse(p[2], Inv),
                AllocBytes = long.Parse(p[3], Inv),
                Digest = p[4],
            };
        }
    }

    struct TimedRun
    {
        public double Ms;
        public long AllocBytes;
        public double GcPauseMs;
        public int G0, G1, G2;
        public string Digest;
        public string Status;
        public long Metric;
    }

    struct BuildRun
    {
        public double AppendMs, CopyMs, CompactMs;
        public long AllocBytes;
        public string Digest;
    }

    static List<(string id, string path)> LoadSelection(string dataDir)
    {
        string csv = Path.Combine(dataDir, "selection.csv");
        var list = new List<(string, string)>();
        foreach (string line in File.ReadLines(csv).Skip(1)) {
            if (string.IsNullOrWhiteSpace(line)) continue;
            string[] cols = line.Split(',');
            list.Add((cols[0].Trim(), Path.Combine(dataDir, "meshes", cols[1].Trim())));
        }
        return list;
    }

    static double Median(double[] vals)
    {
        if (vals.Length == 0) return 0;
        double[] copy = (double[])vals.Clone();
        Array.Sort(copy);
        int m = copy.Length / 2;
        return (copy.Length & 1) == 1 ? copy[m] : 0.5 * (copy[m - 1] + copy[m]);
    }

    static string WorkerDll(string benchRoot, string workerDir, string dllName)
    {
        string p = Path.Combine(benchRoot, workerDir, "bin", "Release", "net10.0", dllName);
        if (!File.Exists(p))
            throw new FileNotFoundException($"Missing built worker DLL (build {workerDir} in Release first): {p}");
        return p;
    }

    static string FindBenchRoot()
    {
        for (var dir = new DirectoryInfo(AppContext.BaseDirectory); dir != null; dir = dir.Parent) {
            if (File.Exists(Path.Combine(dir.FullName, "LayoutStudyBenchmark.csproj")))
                return dir.FullName;
        }
        throw new InvalidOperationException("Cannot find LayoutStudyBenchmark root directory");
    }

    // ---- B.2: EventPipe 1 kHz CPU & Allocation/GC Profiler ----

    enum Bucket { DVectorRead, YieldLoop, DictHash, AllocGC, RealCalc }

    static bool IsIdleOrWaitFrame(string name)
    {
        if (string.IsNullOrEmpty(name)) return false;
        return name.Contains("Thread.Sleep", StringComparison.Ordinal)
            || name.Contains("WaitOne", StringComparison.Ordinal)
            || name.Contains("Monitor.Wait", StringComparison.Ordinal)
            || name.Contains("ManualResetEvent", StringComparison.Ordinal)
            || name.Contains("LowLevelLifoSemaphore", StringComparison.Ordinal)
            || name.Contains("PortableThreadPool", StringComparison.Ordinal)
            || name.Contains("ThreadPoolWorkQueue", StringComparison.Ordinal)
            || name.Contains("WaitForMultipleObjects", StringComparison.Ordinal)
            || name.Contains("WaitForSingleObject", StringComparison.Ordinal)
            || name.Contains("pthread_cond", StringComparison.Ordinal)
            || name.Contains("futex", StringComparison.Ordinal)
            || name.Contains("epoll_wait", StringComparison.Ordinal)
            || name.Contains("sched_yield", StringComparison.Ordinal)
            || name.Contains("System.Threading.SpinWait", StringComparison.Ordinal)
            || name.Contains("Task.SpinThenBlockingWait", StringComparison.Ordinal)
            || name.Contains("WorkerEntry.RunProfileChild", StringComparison.Ordinal)
            || name.Contains("File.Exists", StringComparison.Ordinal);
    }

    static bool IsAllocOrGcFrame(string name)
    {
        if (string.IsNullOrEmpty(name)) return false;
        return name.Contains("gc_heap", StringComparison.OrdinalIgnoreCase)
            || name.Contains("GCHeap", StringComparison.Ordinal)
            || name.Contains("WKS::", StringComparison.Ordinal)
            || name.Contains("SVR::", StringComparison.Ordinal)
            || name.Contains("JIT_New", StringComparison.Ordinal)
            || name.Contains("JIT_Box", StringComparison.Ordinal)
            || name.Contains("JIT_TrialAlloc", StringComparison.Ordinal)
            || name.Contains("AllocateObject", StringComparison.Ordinal)
            || name.Contains("AllocateArray", StringComparison.Ordinal)
            || name.Contains("AllocateSzArray", StringComparison.Ordinal)
            || name.Contains("gc_alloc", StringComparison.OrdinalIgnoreCase)
            || name.Contains("RHpNew", StringComparison.Ordinal)
            || name.Contains("GCInterface", StringComparison.Ordinal)
            || name.Contains("GC::", StringComparison.Ordinal)
            || name.Contains("SpanHelpers.Clear", StringComparison.Ordinal)
            || name.Contains("Buffer.ZeroMemory", StringComparison.Ordinal)
            || name.Contains("libcoreclr!WKS", StringComparison.Ordinal)
            || name.Contains("libcoreclr!SVR", StringComparison.Ordinal)
            || name.Contains("libcoreclr!JIT_New", StringComparison.Ordinal)
            || name.Contains("libcoreclr!Allocate", StringComparison.Ordinal)
            || name.Contains("libcoreclr!Alloc", StringComparison.Ordinal)
            || name.Contains("libcoreclr!GC", StringComparison.Ordinal)
            || name.Contains("System.GC.", StringComparison.Ordinal)
            || name.Contains("PollGC", StringComparison.Ordinal);
    }

    static bool IsYieldIteratorFrame(string name)
    {
        if (string.IsNullOrEmpty(name)) return false;
        if (name.Contains(">d__", StringComparison.Ordinal)) {
            return name.Contains("g3.", StringComparison.Ordinal)
                || name.Contains("gs.", StringComparison.Ordinal);
        }
        if (name.Contains("SmallListSet.Itr", StringComparison.Ordinal)
            || name.Contains("DMesh3.VtxVerticesItr", StringComparison.Ordinal)
            || name.Contains("DMesh3.VtxTrianglesItr", StringComparison.Ordinal)
            || name.Contains("DMesh3.VtxEdgesItr", StringComparison.Ordinal)
            || name.Contains("DMesh3.TriTrianglesItr", StringComparison.Ordinal)
            || name.Contains("DMesh3.VertexIndices", StringComparison.Ordinal)
            || name.Contains("DMesh3.TriangleIndices", StringComparison.Ordinal)
            || name.Contains("DMesh3.EdgeIndices", StringComparison.Ordinal)
            || name.Contains("RefCountVector.GetEnumerator", StringComparison.Ordinal)
            || name.Contains("MeshIterators.", StringComparison.Ordinal)) {
            return true;
        }
        return false;
    }

    static bool IsDictOrHashSetFrame(string name)
    {
        if (string.IsNullOrEmpty(name)) return false;
        return name.Contains("System.Collections.Generic.Dictionary`", StringComparison.Ordinal)
            || name.Contains("System.Collections.Generic.HashSet`", StringComparison.Ordinal);
    }

    static bool IsDictOrHashSetHelper(string name)
    {
        if (string.IsNullOrEmpty(name)) return false;
        return name.Contains("EqualityComparer", StringComparison.Ordinal)
            || name.Contains("GetHashCode", StringComparison.Ordinal)
            || name.Contains("HashHelpers", StringComparison.Ordinal)
            || name.Contains(".Equals(", StringComparison.Ordinal)
            || name.Contains("System.Collections.Generic.Dictionary", StringComparison.Ordinal)
            || name.Contains("System.Collections.Generic.HashSet", StringComparison.Ordinal);
    }

    static bool IsDVectorDirectFrame(string name)
    {
        if (string.IsNullOrEmpty(name)) return false;
        if (name.Contains("g3.DVector`", StringComparison.Ordinal)) {
            return name.Contains("get_Item", StringComparison.Ordinal)
                || name.Contains("get_Length", StringComparison.Ordinal)
                || name.Contains("get_size", StringComparison.Ordinal)
                || name.Contains("get_back", StringComparison.Ordinal)
                || name.Contains("get_front", StringComparison.Ordinal)
                || name.Contains("RawBlock", StringComparison.Ordinal)
                || name.Contains("GetBuffer", StringComparison.Ordinal)
                || name.Contains("FastGetBuffer", StringComparison.Ordinal);
        }
        if (name.Contains("g3.DVectorArray", StringComparison.Ordinal))
            return name.Contains("get_Item", StringComparison.Ordinal);
        if (name.Contains("g3.RefCountVector.", StringComparison.Ordinal)) {
            return name.Contains("isValid", StringComparison.Ordinal)
                || name.Contains("refCount", StringComparison.Ordinal)
                || name.Contains("get_count", StringComparison.Ordinal)
                || name.Contains("get_max_index", StringComparison.Ordinal);
        }
        return false;
    }

    static bool IsDMeshReadAccessorFrame(string name)
    {
        if (string.IsNullOrEmpty(name)) return false;
        if (name.Contains("g3.DMesh3.GetVertex", StringComparison.Ordinal)
            || name.Contains("g3.DMesh3.GetTriangle", StringComparison.Ordinal)
            || name.Contains("g3.DMesh3.GetTriVertices", StringComparison.Ordinal)
            || name.Contains("g3.DMesh3.GetTriEdges", StringComparison.Ordinal)
            || name.Contains("g3.DMesh3.GetTriBounds", StringComparison.Ordinal)
            || name.Contains("g3.DMesh3.GetTriCentroid", StringComparison.Ordinal)
            || name.Contains("g3.DMesh3.GetTriNormal", StringComparison.Ordinal)
            || name.Contains("g3.DMesh3.GetTriArea", StringComparison.Ordinal)
            || name.Contains("g3.DMesh3.GetEdge", StringComparison.Ordinal)
            || name.Contains("g3.DMesh3.IsVertex", StringComparison.Ordinal)
            || name.Contains("g3.DMesh3.IsTriangle", StringComparison.Ordinal)
            || name.Contains("g3.DMesh3.IsEdge", StringComparison.Ordinal)
            || name.Contains("g3.DMesh3.GetVtx", StringComparison.Ordinal)
            || name.Contains("g3.DMesh3.edge_other_v", StringComparison.Ordinal)
            || name.Contains("g3.DMesh3.tri_has_v", StringComparison.Ordinal)
            || name.Contains("g3.DMesh3.find_edge", StringComparison.Ordinal)
            || name.Contains("g3.SmallListSet.Count", StringComparison.Ordinal)
            || name.Contains("g3.SmallListSet.Contains", StringComparison.Ordinal)
            || name.Contains("g3.SmallListSet.Find", StringComparison.Ordinal)
            || name.Contains("g3.SmallListSet.First", StringComparison.Ordinal)
            || name.Contains("g3.SmallListSet.Enumerate", StringComparison.Ordinal)) {
            return !IsYieldIteratorFrame(name);
        }
        return false;
    }

    static bool IsHarnessSetupFrame(List<string> frames)
    {
        // Exclude the per-iteration input clone `new DMesh3(pc.Source)` inside WorkerEntry.ExecuteOnce
        for (int i = 0; i < frames.Count - 1; ++i) {
            if (frames[i].Contains("WorkerEntry.MeshDigest", StringComparison.Ordinal))
                return true;
            if (frames[i].Contains("g3.DMesh3..ctor", StringComparison.Ordinal)
                && frames[i + 1].Contains("WorkerEntry.ExecuteOnce", StringComparison.Ordinal))
                return true;
        }
        return false;
    }

    static string ShortFrameName(string full)
    {
        if (string.IsNullOrEmpty(full)) return "<unknown>";
        int idx = full.IndexOf('(');
        string s = idx > 0 ? full.Substring(0, idx) : full;
        if (s.StartsWith("geometry3Sharp!", StringComparison.Ordinal))
            s = s.Substring("geometry3Sharp!".Length);
        else if (s.StartsWith("System.Private.CoreLib!", StringComparison.Ordinal))
            s = s.Substring("System.Private.CoreLib!".Length);
        return s;
    }

    static (Bucket bucket, bool isDirectDVec, string hotFrame, string allocCallerBucket) ClassifyStack(List<string> frames)
    {
        string leaf = frames[0];

        // 1. Alloc / GC at leaf or immediate runtime frame (depth 0..2), including UNMANAGED_CODE_TIME in allocators/resizes
        for (int i = 0; i < Math.Min(3, frames.Count); ++i) {
            if (IsAllocOrGcFrame(frames[i])) {
                string caller = "other";
                for (int j = i + 1; j < frames.Count; ++j) {
                    string f = frames[j];
                    if (IsAllocOrGcFrame(f) || f.Contains("libcoreclr!", StringComparison.Ordinal) || f.StartsWith("UNMANAGED", StringComparison.Ordinal))
                        continue;
                    if (IsYieldIteratorFrame(f)) { caller = "yield"; break; }
                    if (IsDictOrHashSetFrame(f)) { caller = "dict/hash"; break; }
                    if (f.Contains("g3.DVector", StringComparison.Ordinal)) { caller = "dvector"; break; }
                    caller = ShortFrameName(f);
                    break;
                }
                return (Bucket.AllocGC, false, ShortFrameName(frames[i]), caller);
            }
        }
        if (leaf.StartsWith("UNMANAGED", StringComparison.Ordinal) && frames.Count > 1) {
            string c1 = frames[1];
            if (c1.Contains("Array.Resize", StringComparison.Ordinal)
                || c1.Contains(".Grow", StringComparison.Ordinal)
                || c1.Contains("DVector`1.resize", StringComparison.Ordinal)
                || c1.Contains("DVector`1.Add", StringComparison.Ordinal)
                || c1.Contains("DVector`1..ctor", StringComparison.Ordinal)
                || c1.Contains("Dictionary`2.Resize", StringComparison.Ordinal)
                || c1.Contains("HashSet`1.SetCapacity", StringComparison.Ordinal)
                || c1.Contains("List`1.Grow", StringComparison.Ordinal)) {
                return (Bucket.AllocGC, false, "UNMANAGED@" + ShortFrameName(c1), ShortFrameName(c1));
            }
        }

        // 2. Yield return state machine at leaf (or immediate dispatch helper depth 0..2)
        for (int i = 0; i < Math.Min(3, frames.Count); ++i) {
            if (IsYieldIteratorFrame(frames[i]))
                return (Bucket.YieldLoop, false, ShortFrameName(frames[i]), null);
        }

        // 3. Dictionary / HashSet at leaf or calling GetHashCode/Equals/HashHelpers/Array.Copy
        if (IsDictOrHashSetFrame(leaf))
            return (Bucket.DictHash, false, ShortFrameName(leaf), null);
        if (IsDictOrHashSetHelper(leaf) || leaf.Contains("Buffer.Memmove", StringComparison.Ordinal) || leaf.Contains("Array.Copy", StringComparison.Ordinal)) {
            for (int i = 1; i < Math.Min(6, frames.Count); ++i) {
                if (IsDictOrHashSetFrame(frames[i]))
                    return (Bucket.DictHash, false, ShortFrameName(frames[i]), null);
            }
        }

        // 4. DVector direct reads or DMesh3 indexed read accessors at leaf
        if (IsDVectorDirectFrame(leaf))
            return (Bucket.DVectorRead, true, ShortFrameName(leaf), null);
        if (IsDMeshReadAccessorFrame(leaf))
            return (Bucket.DVectorRead, false, ShortFrameName(leaf), null);
        if (frames.Count > 1 && leaf.Contains("List`1.get_Item", StringComparison.Ordinal) && IsDVectorDirectFrame(frames[1]))
            return (Bucket.DVectorRead, true, ShortFrameName(frames[1]), null);

        // 5. Real calculation
        string chosen = ShortFrameName(leaf);
        if (chosen.Contains("Monitor.Enter", StringComparison.Ordinal)) {
            for (int i = 1; i < Math.Min(6, frames.Count); ++i) {
                string fn = ShortFrameName(frames[i]);
                if (!fn.Contains("Monitor.", StringComparison.Ordinal) && !fn.StartsWith("UNMANAGED", StringComparison.Ordinal)) {
                    chosen = "Monitor.Enter@" + fn;
                    break;
                }
            }
        } else if (leaf.StartsWith("UNMANAGED", StringComparison.Ordinal) || leaf.StartsWith("?!", StringComparison.Ordinal)) {
            for (int i = 1; i < Math.Min(6, frames.Count); ++i) {
                if (frames[i].Contains("g3.", StringComparison.Ordinal) || frames[i].Contains("gs.", StringComparison.Ordinal)) {
                    chosen = ShortFrameName(frames[i]);
                    break;
                }
            }
        }
        return (Bucket.RealCalc, false, chosen, null);
    }

    sealed class ProfileStats
    {
        public string ModelId, Status;
        public int Iters;
        public double WallMs, AllocMb, GcPauseMs, VmHwmMb;
        public int G0, G1, G2;
        public long TotalActiveSamples, DirectDVecSamples, DMeshReadSamples, YieldSamples, DictHashSamples, AllocGcSamples, RealCalcSamples;
        public Dictionary<string, long> TopByBucketDVec = new Dictionary<string, long>();
        public Dictionary<string, long> TopByBucketYield = new Dictionary<string, long>();
        public Dictionary<string, long> TopByBucketDict = new Dictionary<string, long>();
        public Dictionary<string, long> TopByBucketAlloc = new Dictionary<string, long>();
        public Dictionary<string, long> TopByBucketCalc = new Dictionary<string, long>();
        public Dictionary<string, long> AllocCallers = new Dictionary<string, long>();
        public Dictionary<string, long> AllocBytesByType = new Dictionary<string, long>();

        // Wall-time fractions summing to 100%: CLR exact GC pause share + scaled active managed samples
        double NonGcScale => Math.Max(0.0, 1.0 - Math.Min(1.0, GcPauseMs / Math.Max(0.001, WallMs)));
        public double GcWallPct => WallMs > 0 ? 100.0 * Math.Min(1.0, GcPauseMs / WallMs) : 0;
        public double DVecPct => TotalActiveSamples > 0 ? 100.0 * NonGcScale * (DirectDVecSamples + DMeshReadSamples) / TotalActiveSamples : 0;
        public double DirectDVecPct => TotalActiveSamples > 0 ? 100.0 * NonGcScale * DirectDVecSamples / TotalActiveSamples : 0;
        public double YieldPct => TotalActiveSamples > 0 ? 100.0 * NonGcScale * YieldSamples / TotalActiveSamples : 0;
        public double DictPct => TotalActiveSamples > 0 ? 100.0 * NonGcScale * DictHashSamples / TotalActiveSamples : 0;
        public double AllocPct => GcWallPct + (TotalActiveSamples > 0 ? 100.0 * NonGcScale * AllocGcSamples / TotalActiveSamples : 0);
        public double CalcPct => TotalActiveSamples > 0 ? 100.0 * NonGcScale * RealCalcSamples / TotalActiveSamples : 0;
    }

    static void Inc(Dictionary<string, long> dict, string key, long delta = 1)
    {
        if (dict.TryGetValue(key, out long v)) dict[key] = v + delta;
        else dict[key] = delta;
    }

    static ProfileStats ProfileOne(string baselineDll, string feature, string modelId, string meshPath, double minMs)
    {
        string tmpDir = Path.Combine(Path.GetTempPath(), "g7_layout_ep_" + Guid.NewGuid().ToString("N")[..8]);
        Directory.CreateDirectory(tmpDir);
        string readyFile = Path.Combine(tmpDir, "ready");
        string goFile = Path.Combine(tmpDir, "go");
        string doneFile = Path.Combine(tmpDir, "done");
        string stopFile = Path.Combine(tmpDir, "stop");
        string tracePath = Path.Combine(tmpDir, "trace.nettrace");
        string etlxPath = Path.Combine(tmpDir, "trace.etlx");

        try {
            var psi = new ProcessStartInfo("dotnet") {
                RedirectStandardOutput = true,
                RedirectStandardError = true,
                UseShellExecute = false,
            };
            psi.ArgumentList.Add(baselineDll);
            psi.ArgumentList.Add("profile-child");
            psi.ArgumentList.Add(feature);
            psi.ArgumentList.Add(meshPath);
            psi.ArgumentList.Add(minMs.ToString(Inv));
            psi.ArgumentList.Add(readyFile);
            psi.ArgumentList.Add(goFile);
            psi.ArgumentList.Add(doneFile);
            psi.ArgumentList.Add(stopFile);

            using var proc = Process.Start(psi);
            var stdoutLines = new List<string>();
            var stderrLines = new List<string>();
            var outTask = Task.Run(() => {
                string line;
                while ((line = proc.StandardOutput.ReadLine()) != null)
                    stdoutLines.Add(line);
            });
            var errTask = Task.Run(() => {
                string line;
                while ((line = proc.StandardError.ReadLine()) != null)
                    stderrLines.Add(line);
            });

            var waitSw = Stopwatch.StartNew();
            while (!File.Exists(readyFile)) {
                if (proc.HasExited)
                    throw new InvalidOperationException($"Profile child exited early ({proc.ExitCode}): {string.Join(" | ", stderrLines)}");
                if (waitSw.Elapsed.TotalSeconds > 240)
                    throw new TimeoutException($"Warmup timed out on {feature}/{modelId}");
                Thread.Sleep(10);
            }

            // Attach EventPipe: 1 kHz SampleProfiler + Runtime GC (Verbose for AllocationTick) + JIT/Loader/Type for symbols
            var providers = new List<EventPipeProvider> {
                new EventPipeProvider("Microsoft-DotNETCore-SampleProfiler", EventLevel.Informational, 0x0000F00000000000),
                new EventPipeProvider("Microsoft-Windows-DotNETRuntime", EventLevel.Verbose,
                    (long)(ClrTraceEventParser.Keywords.GC | ClrTraceEventParser.Keywords.Jit | ClrTraceEventParser.Keywords.Loader | ClrTraceEventParser.Keywords.Type)),
            };
            var client = new DiagnosticsClient(proc.Id);
            using (EventPipeSession session = client.StartEventPipeSession(providers, requestRundown: true, circularBufferMB: 256)) {
                Task copyTask = Task.Run(() => {
                    using var fs = File.Create(tracePath);
                    session.EventStream.CopyTo(fs);
                });

                File.WriteAllText(goFile, "go");

                while (!File.Exists(doneFile)) {
                    if (proc.HasExited)
                        break;
                    Thread.Sleep(15);
                }

                try { session.Stop(); } catch { }
                copyTask.Wait(TimeSpan.FromSeconds(60));
                File.WriteAllText(stopFile, "stop");
            }

            proc.WaitForExit(30000);
            outTask.Wait(5000);
            errTask.Wait(5000);

            string resLine = stdoutLines.FirstOrDefault(l => l.StartsWith("PROFILE_RESULT|", StringComparison.Ordinal));
            if (resLine == null)
                throw new InvalidOperationException($"No PROFILE_RESULT for {feature}/{modelId}: {string.Join(" | ", stderrLines)}");

            string[] p = resLine.Split('|');
            var stats = new ProfileStats {
                ModelId = modelId,
                Iters = int.Parse(p[1], Inv),
                WallMs = double.Parse(p[2], Inv),
                AllocMb = long.Parse(p[3], Inv) / (1024.0 * 1024.0),
                GcPauseMs = double.Parse(p[4], Inv),
                G0 = int.Parse(p[5], Inv),
                G1 = int.Parse(p[6], Inv),
                G2 = int.Parse(p[7], Inv),
                VmHwmMb = long.Parse(p[8], Inv) / 1024.0,
                Status = p[10],
            };

            string createdEtlx = TraceLog.CreateFromEventPipeDataFile(tracePath, etlxPath, new TraceLogOptions { ContinueOnError = true });
            using (var traceLog = new TraceLog(createdEtlx)) {
                var frames = new List<string>(64);
                foreach (TraceEvent ev in traceLog.Events) {
                    if (ev is Microsoft.Diagnostics.Tracing.Parsers.Clr.GCAllocationTickTraceData tick) {
                        string tname = string.IsNullOrEmpty(tick.TypeName) ? "<unknown>" : tick.TypeName;
                        Inc(stats.AllocBytesByType, tname, tick.AllocationAmount64);
                        continue;
                    }
                    if (!ev.ProviderName.Contains("SampleProfiler", StringComparison.OrdinalIgnoreCase))
                        continue;
                    TraceCallStack cs = ev.CallStack();
                    if (cs == null)
                        continue;
                    frames.Clear();
                    bool hasG3Work = false;
                    for (var cur = cs; cur != null; cur = cur.Caller) {
                        string mname = cur.CodeAddress?.FullMethodName;
                        if (string.IsNullOrEmpty(mname))
                            mname = cur.CodeAddress?.ModuleName + "!" + cur.CodeAddress?.Address.ToString("X");
                        frames.Add(mname);
                        if (!hasG3Work && (mname.Contains("g3.", StringComparison.Ordinal)
                            || mname.Contains("gs.", StringComparison.Ordinal)
                            || mname.Contains("WorkerEntry.ExecuteOnce", StringComparison.Ordinal))) {
                            hasG3Work = true;
                        }
                    }
                    if (!hasG3Work || frames.Count == 0)
                        continue;
                    if (IsIdleOrWaitFrame(frames[0]) || (frames.Count > 1 && IsIdleOrWaitFrame(frames[1])))
                        continue;
                    if (IsHarnessSetupFrame(frames))
                        continue;

                    stats.TotalActiveSamples++;
                    var (bucket, isDirectDVec, hotFrame, allocCaller) = ClassifyStack(frames);
                    switch (bucket) {
                        case Bucket.DVectorRead:
                            if (isDirectDVec) stats.DirectDVecSamples++; else stats.DMeshReadSamples++;
                            Inc(stats.TopByBucketDVec, hotFrame);
                            break;
                        case Bucket.YieldLoop:
                            stats.YieldSamples++;
                            Inc(stats.TopByBucketYield, hotFrame);
                            break;
                        case Bucket.DictHash:
                            stats.DictHashSamples++;
                            Inc(stats.TopByBucketDict, hotFrame);
                            break;
                        case Bucket.AllocGC:
                            stats.AllocGcSamples++;
                            Inc(stats.TopByBucketAlloc, hotFrame);
                            if (allocCaller != null) Inc(stats.AllocCallers, allocCaller);
                            break;
                        case Bucket.RealCalc:
                            stats.RealCalcSamples++;
                            Inc(stats.TopByBucketCalc, hotFrame);
                            break;
                    }
                }
            }
            return stats;
        } finally {
            try { Directory.Delete(tmpDir, recursive: true); } catch { }
        }
    }

    static void MergeInto(Dictionary<string, long> dst, Dictionary<string, long> src)
    {
        foreach (var kv in src) {
            if (dst.TryGetValue(kv.Key, out long v)) dst[kv.Key] = v + kv.Value;
            else dst[kv.Key] = kv.Value;
        }
    }

    static string FormatTop(Dictionary<string, long> dict, long denom, int take = 6)
    {
        if (dict.Count == 0 || denom == 0) return "(none)";
        return string.Join(", ", dict.OrderByDescending(kv => kv.Value).Take(take)
            .Select(kv => string.Format(Inv, "{0} ({1:F1}%)", kv.Key, 100.0 * kv.Value / denom)));
    }

    static int RunProfileMode(string dataDir, string featureArg, double minMs, string modelFilter = null)
    {
        string benchRoot = FindBenchRoot();
        string baselineDll = WorkerDll(benchRoot, "BaselineWorker", "BaselineWorker.dll");
        var models = LoadSelection(dataDir);
        if (!string.IsNullOrEmpty(modelFilter)) {
            var wanted = new HashSet<string>(modelFilter.Split(','));
            models = models.Where(m => wanted.Contains(m.id)).ToList();
        }
        string[] features = featureArg == "all" ? AllFeatures : featureArg.Split(',');

        Console.WriteLine($"# Part B.2 EventPipe CPU + GC/Allocation Profile ({models.Count} Thingi10K models, minMs={minMs}, Baseline unmodified library)");
        Console.WriteLine();

        foreach (string feat in features) {
            Console.WriteLine($"## Feature: {feat}");
            Console.WriteLine("| model | status | iters | ms/iter | samples | DVector+DMesh reads (direct) | yield return | Dict/HashSet | Alloc/GC (GC pause%) | Real calc | alloc MB/iter | G0/G1/G2 | VmHWM MB |");
            Console.WriteLine("|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|---:|");
            Console.Out.Flush();

            var allStats = new List<ProfileStats>();
            var aggDVec = new Dictionary<string, long>();
            var aggYield = new Dictionary<string, long>();
            var aggDict = new Dictionary<string, long>();
            var aggAlloc = new Dictionary<string, long>();
            var aggCalc = new Dictionary<string, long>();
            var aggAllocTypes = new Dictionary<string, long>();
            long totSamples = 0, totAllocBytes = 0;

            foreach (var (id, path) in models) {
                ProfileStats s = ProfileOne(baselineDll, feat, id, path, minMs);
                allStats.Add(s);
                totSamples += s.TotalActiveSamples;
                MergeInto(aggDVec, s.TopByBucketDVec);
                MergeInto(aggYield, s.TopByBucketYield);
                MergeInto(aggDict, s.TopByBucketDict);
                MergeInto(aggAlloc, s.TopByBucketAlloc);
                MergeInto(aggCalc, s.TopByBucketCalc);
                MergeInto(aggAllocTypes, s.AllocBytesByType);
                foreach (var kv in s.AllocBytesByType) totAllocBytes += kv.Value;

                Console.WriteLine(string.Format(Inv,
                    "| {0} | {1} | {2} | {3:F1} | {4} | {5:F1}% ({6:F1}%) | {7:F1}% | {8:F1}% | {9:F1}% ({10:F1}%) | {11:F1}% | {12:F1} | {13}/{14}/{15} | {16:F1} |",
                    s.ModelId, s.Status, s.Iters, s.WallMs / s.Iters, s.TotalActiveSamples,
                    s.DVecPct, s.DirectDVecPct, s.YieldPct, s.DictPct, s.AllocPct, s.GcWallPct, s.CalcPct,
                    s.AllocMb / s.Iters, s.G0, s.G1, s.G2, s.VmHwmMb));
                Console.Out.Flush();
            }

            void PrintSummary(string label, List<ProfileStats> subset) {
                if (subset.Count == 0) return;
                Console.WriteLine(string.Format(Inv,
                    "{0} ({1} models) MEDIANS: DVector+DMesh={2:F1}% (direct={3:F1}%), yield={4:F1}%, Dict/HashSet={5:F1}%, Alloc/GC={6:F1}% (GC pause={7:F1}%), RealCalc={8:F1}%, alloc={9:F1} MB/iter, VmHWM={10:F1} MB",
                    label, subset.Count,
                    Median(subset.Select(x => x.DVecPct).ToArray()),
                    Median(subset.Select(x => x.DirectDVecPct).ToArray()),
                    Median(subset.Select(x => x.YieldPct).ToArray()),
                    Median(subset.Select(x => x.DictPct).ToArray()),
                    Median(subset.Select(x => x.AllocPct).ToArray()),
                    Median(subset.Select(x => x.GcWallPct).ToArray()),
                    Median(subset.Select(x => x.CalcPct).ToArray()),
                    Median(subset.Select(x => x.AllocMb / x.Iters).ToArray()),
                    Median(subset.Select(x => x.VmHwmMb).ToArray())));
            }

            Console.WriteLine();
            PrintSummary($"SUMMARY {feat} ALL", allStats);
            if (feat == "offset") {
                var okOnly = allStats.Where(x => x.Status == "Success").ToList();
                PrintSummary($"SUMMARY {feat} SUCCESS-ONLY", okOnly);
            }
            Console.WriteLine($"  Top DVector+DMesh frames: {FormatTop(aggDVec, totSamples, 8)}");
            Console.WriteLine($"  Top yield return frames:  {FormatTop(aggYield, totSamples, 8)}");
            Console.WriteLine($"  Top Dict/HashSet frames:  {FormatTop(aggDict, totSamples, 8)}");
            Console.WriteLine($"  Top Alloc/GC frames:      {FormatTop(aggAlloc, totSamples, 6)}");
            Console.WriteLine($"  Top Allocated types:      {FormatTop(aggAllocTypes, Math.Max(1, totAllocBytes), 8)}");
            Console.WriteLine($"  Top RealCalc frames:      {FormatTop(aggCalc, totSamples, 8)}");
            Console.WriteLine();
            Console.Out.Flush();
        }
        return 0;
    }

    // ---- B.3: Interleaved DVector Prototypes (Baseline vs Blocks T[][] vs Single T[] + OLD-vs-OLD Control) ----

    static int RunDVecBenchMode(string dataDir, string featureArg, int defaultRounds, string modelFilter = null)
    {
        string benchRoot = FindBenchRoot();
        string baseDll = WorkerDll(benchRoot, "BaselineWorker", "BaselineWorker.dll");
        string blocksDll = WorkerDll(benchRoot, "BlocksWorker", "BlocksWorker.dll");
        string singleDll = WorkerDll(benchRoot, "SingleWorker", "SingleWorker.dll");

        var oldA = new WorkerHandle("oldA", baseDll);
        var oldB = new WorkerHandle("oldB", baseDll);
        var blocks = new WorkerHandle("blocks", blocksDll);
        var single = new WorkerHandle("single", singleDll);
        WorkerHandle[] arms = { oldA, blocks, single, oldB };

        // 1. Edge-case bit-identity gate (DVector API + TriangleFilterF + ties + degenerates + empty + modified mesh)
        string ecA = oldA.RunEdgeCheck();
        string ecB = oldB.RunEdgeCheck();
        string ecBlk = blocks.RunEdgeCheck();
        string ecSng = single.RunEdgeCheck();
        if (ecA != ecB || ecA != ecBlk || ecA != ecSng)
            throw new InvalidOperationException($"EdgeCheck mismatch! oldA={ecA}, oldB={ecB}, blocks={ecBlk}, single={ecSng}");
        Console.WriteLine($"# Edge-case parity check (DVector + TriangleFilterF + ties + degenerates + empty + modified): OK ({ecA})");

        var allModels = LoadSelection(dataDir);
        var models = allModels;
        if (!string.IsNullOrEmpty(modelFilter)) {
            var wanted = new HashSet<string>(modelFilter.Split(','));
            models = allModels.Where(m => wanted.Contains(m.id)).ToList();
        }
        string[] features = featureArg == "all"
            ? new[] { "meshbuild", "repair", "boolean", "offset", "remesh", "reduce" }
            : featureArg.Split(',');

        foreach (string feat in features) {
            Console.WriteLine();
            if (feat == "meshbuild") {
                RunMeshBuildInterleaved(models, arms, defaultRounds);
                continue;
            }

            // Explicit fast JIT warmup + bit-identity verification on the smallest model
            {
                var (wId, wPath) = allModels[0];
                foreach (var w in arms) { w.ClearCache(); w.Prepare(feat, wPath); }
                TimedRun wA = oldA.RunTimedOnce(feat, wPath);
                TimedRun wBlk = blocks.RunTimedOnce(feat, wPath);
                TimedRun wSng = single.RunTimedOnce(feat, wPath);
                TimedRun wB = oldB.RunTimedOnce(feat, wPath);
                if (wA.Digest != wB.Digest || wA.Digest != wBlk.Digest || wA.Digest != wSng.Digest)
                    throw new InvalidOperationException($"Warmup bit-identity mismatch on {feat}/{wId}: oldA={wA.Digest} oldB={wB.Digest} blk={wBlk.Digest} sng={wSng.Digest}");
            }

            Console.WriteLine($"## Part B.3 Whole-Run Interleaved Benchmark: {feat} ({models.Count} models, Baseline vs Blocks T[][] vs Single T[] + OLD-vs-OLD control)");
            Console.WriteLine("| model | status | rounds | OLD ms | Blocks ms (delta) | Single ms (delta) | ctrl (OLD-B vs OLD-A) | alloc MB (old/blk/sng) | bit-equal |");
            Console.WriteLine("|---|---|---:|---:|---|---|---:|---|---|");
            Console.Out.Flush();

            var dBlk = new List<double>();
            var dSng = new List<double>();
            var dCtrl = new List<double>();
            var dBlkOk = new List<double>();
            var dSngOk = new List<double>();
            var dCtrlOk = new List<double>();

            for (int mi = 0; mi < models.Count; ++mi) {
                var (id, path) = models[mi];
                foreach (var w in arms) { w.ClearCache(); w.Prepare(feat, path); }

                string refDigest = null;
                string refStatus = null;
                double firstMs = 0;

                // Run round 0 first so we can adapt round count for very slow models (> 3 s/iter -> 3 rounds)
                var tList = new List<double>[] { new List<double>(), new List<double>(), new List<double>(), new List<double>() };
                long[] allocs = new long[4];

                int targetRounds = defaultRounds;
                for (int r = 0; r < targetRounds; ++r) {
                    for (int k = 0; k < 4; ++k) {
                        int ai = (r + k) % 4;
                        TimedRun tr = arms[ai].RunTimedOnce(feat, path);
                        if (refDigest == null) {
                            refDigest = tr.Digest;
                            refStatus = tr.Status;
                            firstMs = tr.Ms;
                        } else if (tr.Digest != refDigest) {
                            throw new InvalidOperationException($"Round {r} digest mismatch on {feat}/{id}/{arms[ai].Name}: {tr.Digest} != {refDigest}");
                        }
                        tList[ai].Add(tr.Ms);
                        allocs[ai] = tr.AllocBytes;
                    }
                    if (r == 0 && firstMs > 3000)
                        targetRounds = Math.Min(defaultRounds, 3);
                }

                double mOldA = Median(tList[0].ToArray()), mBlk = Median(tList[1].ToArray()), mSng = Median(tList[2].ToArray()), mOldB = Median(tList[3].ToArray());
                double pBlk = 100.0 * (mBlk - mOldA) / mOldA;
                double pSng = 100.0 * (mSng - mOldA) / mOldA;
                double pCtrl = 100.0 * (mOldB - mOldA) / mOldA;

                dBlk.Add(pBlk); dSng.Add(pSng); dCtrl.Add(pCtrl);
                if (feat == "offset" && refStatus == "Success") {
                    dBlkOk.Add(pBlk); dSngOk.Add(pSng); dCtrlOk.Add(pCtrl);
                }

                Console.WriteLine(string.Format(Inv,
                    "| {0} | {1} | {2} | {3:F1} | {4:F1} ({5:+0.0;-0.0}%) | {6:F1} ({7:+0.0;-0.0}%) | {8:+0.0;-0.0}% | {9:F1}/{10:F1}/{11:F1} | ok |",
                    id, refStatus, targetRounds, mOldA, mBlk, pBlk, mSng, pSng, pCtrl,
                    allocs[0] / (1024.0 * 1024.0), allocs[1] / (1024.0 * 1024.0), allocs[2] / (1024.0 * 1024.0)));
                Console.Out.Flush();
            }

            Console.WriteLine(string.Format(Inv,
                "MEDIAN {0} (10 models): Blocks={1:+0.0;-0.0}% (min={2:+0.0;-0.0}%, max={3:+0.0;-0.0}%), Single={4:+0.0;-0.0}% (min={5:+0.0;-0.0}%, max={6:+0.0;-0.0}%), ctrl={7:+0.0;-0.0}%",
                feat, Median(dBlk.ToArray()), dBlk.Min(), dBlk.Max(),
                Median(dSng.ToArray()), dSng.Min(), dSng.Max(), Median(dCtrl.ToArray())));
            if (feat == "offset" && dBlkOk.Count > 0) {
                Console.WriteLine(string.Format(Inv,
                    "MEDIAN {0} SUCCESS-ONLY ({1} models): Blocks={2:+0.0;-0.0}% (min={3:+0.0;-0.0}%, max={4:+0.0;-0.0}%), Single={5:+0.0;-0.0}% (min={6:+0.0;-0.0}%, max={7:+0.0;-0.0}%), ctrl={8:+0.0;-0.0}%",
                    feat, dBlkOk.Count, Median(dBlkOk.ToArray()), dBlkOk.Min(), dBlkOk.Max(),
                    Median(dSngOk.ToArray()), dSngOk.Min(), dSngOk.Max(), Median(dCtrlOk.ToArray())));
            }
            Console.Out.Flush();
        }
        return 0;
    }

    static void RunMeshBuildInterleaved(List<(string id, string path)> models, WorkerHandle[] arms, int rounds)
    {
        Console.WriteLine($"## Part B.3 Mesh Build & Copy Breakdown ({models.Count} models, rounds={rounds}, interleaved)");
        Console.WriteLine("| model | AppendBuild old/blk/sng ms (blk% / sng% / ctrl%) | Copy old/blk/sng ms (blk% / sng%) | CompactCopy old/blk/sng ms (blk% / sng%) | alloc MB (old/blk/sng) | bit-equal |");
        Console.WriteLine("|---|---|---|---|---|---|");
        Console.Out.Flush();

        var aBlk = new List<double>(); var aSng = new List<double>(); var aCtrl = new List<double>();
        var cBlk = new List<double>(); var cSng = new List<double>();
        var kBlk = new List<double>(); var kSng = new List<double>();

        foreach (var (id, path) in models) {
            foreach (var w in arms) { w.ClearCache(); w.Prepare("meshbuild", path); }

            // Warmup + bit-identity
            BuildRun w0 = arms[0].RunMeshBuildBreakdown(path);
            BuildRun w1 = arms[1].RunMeshBuildBreakdown(path);
            BuildRun w2 = arms[2].RunMeshBuildBreakdown(path);
            BuildRun w3 = arms[3].RunMeshBuildBreakdown(path);
            if (w0.Digest != w1.Digest || w0.Digest != w2.Digest || w0.Digest != w3.Digest)
                throw new InvalidOperationException($"MeshBuild mismatch on {id}");

            double[][] app = { new double[rounds], new double[rounds], new double[rounds], new double[rounds] };
            double[][] cpy = { new double[rounds], new double[rounds], new double[rounds], new double[rounds] };
            double[][] cmp = { new double[rounds], new double[rounds], new double[rounds], new double[rounds] };
            long[] alloc = new long[4];

            for (int r = 0; r < rounds; ++r) {
                for (int k = 0; k < 4; ++k) {
                    int ai = (r + k) % 4;
                    BuildRun br = arms[ai].RunMeshBuildBreakdown(path);
                    app[ai][r] = br.AppendMs;
                    cpy[ai][r] = br.CopyMs;
                    cmp[ai][r] = br.CompactMs;
                    alloc[ai] = br.AllocBytes;
                }
            }

            double ma0 = Median(app[0]), ma1 = Median(app[1]), ma2 = Median(app[2]), ma3 = Median(app[3]);
            double mc0 = Median(cpy[0]), mc1 = Median(cpy[1]), mc2 = Median(cpy[2]);
            double mk0 = Median(cmp[0]), mk1 = Median(cmp[1]), mk2 = Median(cmp[2]);

            double pa1 = 100.0 * (ma1 - ma0) / ma0, pa2 = 100.0 * (ma2 - ma0) / ma0, pa3 = 100.0 * (ma3 - ma0) / ma0;
            double pc1 = 100.0 * (mc1 - mc0) / mc0, pc2 = 100.0 * (mc2 - mc0) / mc0;
            double pk1 = 100.0 * (mk1 - mk0) / mk0, pk2 = 100.0 * (mk2 - mk0) / mk0;

            aBlk.Add(pa1); aSng.Add(pa2); aCtrl.Add(pa3);
            cBlk.Add(pc1); cSng.Add(pc2);
            kBlk.Add(pk1); kSng.Add(pk2);

            Console.WriteLine(string.Format(Inv,
                "| {0} | {1:F1}/{2:F1}/{3:F1} ({4:+0.0;-0.0}% / {5:+0.0;-0.0}% / {6:+0.0;-0.0}%) | {7:F1}/{8:F1}/{9:F1} ({10:+0.0;-0.0}% / {11:+0.0;-0.0}%) | {12:F1}/{13:F1}/{14:F1} ({15:+0.0;-0.0}% / {16:+0.0;-0.0}%) | {17:F1}/{18:F1}/{19:F1} | ok |",
                id, ma0, ma1, ma2, pa1, pa2, pa3,
                mc0, mc1, mc2, pc1, pc2,
                mk0, mk1, mk2, pk1, pk2,
                alloc[0] / (1024.0 * 1024.0), alloc[1] / (1024.0 * 1024.0), alloc[2] / (1024.0 * 1024.0)));
            Console.Out.Flush();
        }

        Console.WriteLine(string.Format(Inv,
            "MEDIAN meshbuild: AppendBuild Blocks={0:+0.0;-0.0}%, Single={1:+0.0;-0.0}% (ctrl={2:+0.0;-0.0}%); Copy Blocks={3:+0.0;-0.0}%, Single={4:+0.0;-0.0}%; CompactCopy Blocks={5:+0.0;-0.0}%, Single={6:+0.0;-0.0}%",
            Median(aBlk.ToArray()), Median(aSng.ToArray()), Median(aCtrl.ToArray()),
            Median(cBlk.ToArray()), Median(cSng.ToArray()),
            Median(kBlk.ToArray()), Median(kSng.ToArray())));
        Console.Out.Flush();
    }

    // ---- B.3: Isolated-process OS Peak Memory (VmHWM) ----

    static (double vmHwmMb, double allocMb, double heapMb, string digest) RunOneRssChild(string workerDll, string feature, string meshPath)
    {
        var psi = new ProcessStartInfo("dotnet") {
            RedirectStandardOutput = true,
            RedirectStandardError = true,
            UseShellExecute = false,
        };
        psi.ArgumentList.Add(workerDll);
        psi.ArgumentList.Add("rss-child");
        psi.ArgumentList.Add(feature);
        psi.ArgumentList.Add(meshPath);

        using var proc = Process.Start(psi);
        string stdout = proc.StandardOutput.ReadToEnd();
        string stderr = proc.StandardError.ReadToEnd();
        proc.WaitForExit();
        if (proc.ExitCode != 0)
            throw new InvalidOperationException($"rss-child failed ({proc.ExitCode}): {stderr}");
        string line = stdout.Split('\n').FirstOrDefault(l => l.StartsWith("RSS_RESULT|", StringComparison.Ordinal));
        if (line == null)
            throw new InvalidOperationException($"No RSS_RESULT: {stdout} | {stderr}");
        string[] p = line.Trim().Split('|');
        return (
            long.Parse(p[7], Inv) / 1024.0,
            long.Parse(p[2], Inv) / (1024.0 * 1024.0),
            long.Parse(p[8], Inv) / (1024.0 * 1024.0),
            p[9]
        );
    }

    static int RunDVecRssMode(string dataDir, string featureArg, string modelFilter = null)
    {
        string benchRoot = FindBenchRoot();
        string baseDll = WorkerDll(benchRoot, "BaselineWorker", "BaselineWorker.dll");
        string blocksDll = WorkerDll(benchRoot, "BlocksWorker", "BlocksWorker.dll");
        string singleDll = WorkerDll(benchRoot, "SingleWorker", "SingleWorker.dll");

        var models = LoadSelection(dataDir);
        if (!string.IsNullOrEmpty(modelFilter)) {
            var wanted = new HashSet<string>(modelFilter.Split(','));
            models = models.Where(m => wanted.Contains(m.id)).ToList();
        }
        string[] features = featureArg == "all"
            ? new[] { "meshbuild", "repair", "boolean", "offset", "remesh", "reduce" }
            : featureArg.Split(',');

        Console.WriteLine($"# Part B.3 Isolated-Process Peak Memory (VmHWM MB) & Allocated MB ({models.Count} models)");
        foreach (string feat in features) {
            Console.WriteLine();
            Console.WriteLine($"## Peak Memory: {feat}");
            Console.WriteLine("| model | VmHWM old / blk / sng MB (blk% / sng% / ctrl%) | Alloc old / blk / sng MB (blk% / sng%) | bit-equal |");
            Console.WriteLine("|---|---|---|---|");
            Console.Out.Flush();

            var rBlk = new List<double>(); var rSng = new List<double>(); var rCtrl = new List<double>();
            var aBlk = new List<double>(); var aSng = new List<double>();

            foreach (var (id, path) in models) {
                var o1 = RunOneRssChild(baseDll, feat, path);
                var bk = RunOneRssChild(blocksDll, feat, path);
                var sg = RunOneRssChild(singleDll, feat, path);
                var o2 = RunOneRssChild(baseDll, feat, path);
                if (o1.digest != bk.digest || o1.digest != sg.digest || o1.digest != o2.digest)
                    throw new InvalidOperationException($"RSS digest mismatch on {feat}/{id}");

                double pb = 100.0 * (bk.vmHwmMb - o1.vmHwmMb) / o1.vmHwmMb;
                double ps = 100.0 * (sg.vmHwmMb - o1.vmHwmMb) / o1.vmHwmMb;
                double pc = 100.0 * (o2.vmHwmMb - o1.vmHwmMb) / o1.vmHwmMb;
                double ab = 100.0 * (bk.allocMb - o1.allocMb) / Math.Max(0.001, o1.allocMb);
                double asg = 100.0 * (sg.allocMb - o1.allocMb) / Math.Max(0.001, o1.allocMb);

                rBlk.Add(pb); rSng.Add(ps); rCtrl.Add(pc);
                aBlk.Add(ab); aSng.Add(asg);

                Console.WriteLine(string.Format(Inv,
                    "| {0} | {1:F1} / {2:F1} / {3:F1} ({4:+0.0;-0.0}% / {5:+0.0;-0.0}% / {6:+0.0;-0.0}%) | {7:F1} / {8:F1} / {9:F1} ({10:+0.0;-0.0}% / {11:+0.0;-0.0}%) | ok |",
                    id, o1.vmHwmMb, bk.vmHwmMb, sg.vmHwmMb, pb, ps, pc,
                    o1.allocMb, bk.allocMb, sg.allocMb, ab, asg));
                Console.Out.Flush();
            }

            Console.WriteLine(string.Format(Inv,
                "MEDIAN {0} VmHWM: Blocks={1:+0.0;-0.0}% (max={2:+0.0;-0.0}%), Single={3:+0.0;-0.0}% (max={4:+0.0;-0.0}%), ctrl={5:+0.0;-0.0}%; Alloc: Blocks={6:+0.0;-0.0}%, Single={7:+0.0;-0.0}%",
                feat, Median(rBlk.ToArray()), rBlk.Max(), Median(rSng.ToArray()), rSng.Max(), Median(rCtrl.ToArray()),
                Median(aBlk.ToArray()), Median(aSng.ToArray())));
            Console.Out.Flush();
        }
        return 0;
    }

    static int Main(string[] args)
    {
        if (args.Length < 2) {
            Console.Error.WriteLine("Usage: LayoutStudyBenchmark <profile|dvec-bench|dvec-rss> <thingi-dir> [feature|all] [minMsOrRounds] [modelFilter]");
            return 2;
        }
        string mode = args[0];
        string dataDir = args[1];
        string feat = args.Length > 2 ? args[2] : "all";
        if (mode == "profile") {
            double minMs = args.Length > 3 ? double.Parse(args[3], Inv) : 2500.0;
            string modelFilter = args.Length > 4 ? args[4] : null;
            return RunProfileMode(dataDir, feat, minMs, modelFilter);
        }
        if (mode == "dvec-bench") {
            int rounds = args.Length > 3 ? int.Parse(args[3], Inv) : 5;
            string modelFilter = args.Length > 4 ? args[4] : null;
            return RunDVecBenchMode(dataDir, feat, rounds, modelFilter);
        }
        if (mode == "dvec-rss") {
            string modelFilter = args.Length > 3 ? args[3] : null;
            return RunDVecRssMode(dataDir, feat, modelFilter);
        }
        Console.Error.WriteLine($"Unknown mode: {mode}");
        return 2;
    }
}
