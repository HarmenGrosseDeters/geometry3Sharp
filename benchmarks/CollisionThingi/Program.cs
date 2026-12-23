// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
// Group B measurement driver for MeshSweepCollision, ContinuousCollision and ExactContinuousCollision (#3423).
// Runs library code only; all ground-truth judging is performed independently outside C#.
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Text;
using System.Text.Json;
using g3;

namespace CollisionThingi
{
    internal static class Program
    {
        static int Main(string[] args)
        {
            if (args.Length < 1) {
                Console.Error.WriteLine("usage: CollisionThingi <extract-mesh|run-sweep|run-queries> ...");
                return 2;
            }
            try {
                switch (args[0]) {
                    case "extract-mesh":
                        return CmdExtractMesh(args);
                    case "run-sweep":
                        return CmdRunSweep(args);
                    case "run-queries":
                        return CmdRunQueries(args);
                    default:
                        Console.Error.WriteLine("unknown command: " + args[0]);
                        return 2;
                }
            } catch (Exception ex) {
                Console.Error.WriteLine(ex.GetType().Name + ": " + ex.Message);
                return 1;
            }
        }

        // extract-mesh <in_mesh> <out.g3m1>
        // Reads a Thingi10K mesh via StandardMeshReader, compacts into contiguous vertex/triangle/edge IDs,
        // and dumps bit-exact float64 vertices, int32 triangles and int32 edges (magic "G3M1").
        static int CmdExtractMesh(string[] args)
        {
            if (args.Length < 3) {
                Console.Error.WriteLine("usage: extract-mesh <in_mesh> <out.g3m1>");
                return 2;
            }
            string inPath = args[1];
            string outPath = args[2];

            DMesh3 mesh = StandardMeshReader.ReadMergedMesh(inPath);
            if (mesh == null || mesh.VertexCount == 0 || mesh.TriangleCount == 0) {
                EmitJson(new Dictionary<string, object> {
                    ["ok"] = false,
                    ["error"] = mesh == null ? "StandardMeshReader.ReadMergedMesh returned null" : "Loaded mesh has zero vertices or triangles"
                });
                return 0;
            }
            DMesh3 compact = new DMesh3(mesh, true, MeshComponents.None);
            int nV = compact.VertexCount;
            int nT = compact.TriangleCount;
            int nE = compact.EdgeCount;
            if (nV != compact.MaxVertexID || nT != compact.MaxTriangleID || nE != compact.MaxEdgeID) {
                EmitJson(new Dictionary<string, object> {
                    ["ok"] = false,
                    ["error"] = "Compact mesh IDs are not contiguous"
                });
                return 0;
            }
            for (int v = 0; v < nV; ++v) {
                Vector3d p = compact.GetVertex(v);
                if (!IsFinite(p)) {
                    EmitJson(new Dictionary<string, object> {
                        ["ok"] = false,
                        ["error"] = "Non-finite vertex coordinate in input mesh"
                    });
                    return 0;
                }
            }

            string dir = Path.GetDirectoryName(outPath);
            if (!string.IsNullOrEmpty(dir)) Directory.CreateDirectory(dir);
            using (var fs = new FileStream(outPath, FileMode.Create, FileAccess.Write, FileShare.None))
            using (var bw = new BinaryWriter(fs, Encoding.ASCII, false)) {
                bw.Write(Encoding.ASCII.GetBytes("G3M1"));
                bw.Write((uint)1);
                bw.Write((uint)nV);
                bw.Write((uint)nT);
                bw.Write((uint)nE);
                bw.Write((uint)0);
                for (int v = 0; v < nV; ++v) {
                    Vector3d p = compact.GetVertex(v);
                    bw.Write(p.x); bw.Write(p.y); bw.Write(p.z);
                }
                for (int t = 0; t < nT; ++t) {
                    Index3i tri = compact.GetTriangle(t);
                    bw.Write(tri.a); bw.Write(tri.b); bw.Write(tri.c);
                }
                for (int e = 0; e < nE; ++e) {
                    Index2i ev = compact.GetEdgeV(e);
                    bw.Write(ev.a); bw.Write(ev.b);
                }
            }
            EmitJson(new Dictionary<string, object> {
                ["ok"] = true,
                ["nV"] = nV,
                ["nT"] = nT,
                ["nE"] = nE
            });
            return 0;
        }

        // run-sweep <in.g3cc> [--modes both|conservative|exact] [--min-sep X] [--max-contacts N]
        // Loads bit-exact G3CC start/end vertices and triangles into DMesh3 A & B, runs MeshSweepCollision
        // with default conservative settings and/or ExactCertification=true, and outputs JSON.
        static int CmdRunSweep(string[] args)
        {
            if (args.Length < 2) {
                Console.Error.WriteLine("usage: run-sweep <in.g3cc> [--modes both|conservative|exact] [--min-sep X] [--max-contacts N]");
                return 2;
            }
            string inPath = args[1];
            string modes = "both";
            double minSep = 0.0;
            int maxContacts = 64;

            for (int i = 2; i < args.Length; ++i) {
                if (args[i] == "--modes" && i + 1 < args.Length) {
                    modes = args[++i];
                } else if (args[i] == "--min-sep" && i + 1 < args.Length) {
                    minSep = double.Parse(args[++i], CultureInfo.InvariantCulture);
                } else if (args[i] == "--max-contacts" && i + 1 < args.Length) {
                    maxContacts = int.Parse(args[++i], CultureInfo.InvariantCulture);
                } else {
                    Console.Error.WriteLine("unknown arg: " + args[i]);
                    return 2;
                }
            }

            if (modes != "both" && modes != "conservative" && modes != "exact") {
                Console.Error.WriteLine("unknown --modes value: " + modes);
                return 2;
            }

            G3ccScene scene = ReadG3cc(inPath);
            DMesh3 meshA = BuildMesh(scene.StartA, scene.TrisA);
            DMesh3 meshB = BuildMesh(scene.StartB, scene.TrisB);

            var payload = new Dictionary<string, object> {
                ["ok"] = true,
                ["nVa"] = meshA.VertexCount,
                ["nTa"] = meshA.TriangleCount,
                ["nEa"] = meshA.EdgeCount,
                ["nVb"] = meshB.VertexCount,
                ["nTb"] = meshB.TriangleCount,
                ["nEb"] = meshB.EdgeCount,
            };

            if (modes == "both" || modes == "conservative") {
                payload["conservative"] = RunOneSweep(meshA, scene.EndA, meshB, scene.EndB, false, minSep, maxContacts);
            }
            if (modes == "both" || modes == "exact") {
                payload["exact"] = RunOneSweep(meshA, scene.EndA, meshB, scene.EndB, true, minSep, maxContacts);
            }
            EmitJson(payload);
            return 0;
        }

        static Dictionary<string, object> RunOneSweep(
            DMesh3 meshA, Vector3d[] endA, DMesh3 meshB, Vector3d[] endB,
            bool exactCert, double minSep, int maxContacts)
        {
            var sweep = new MeshSweepCollision(meshA, endA, meshB, endB);
            sweep.Options = new CcdOptions { MinSeparation = minSep };
            sweep.SubSteps = 4;
            sweep.Parallel = true;
            sweep.CollectAll = false;
            sweep.ExactCertification = exactCert;

            var sw = Stopwatch.StartNew();
            MeshSweepStatus status = sweep.Compute();
            sw.Stop();

            var contacts = new List<Dictionary<string, object>>();
            int totalContacts = sweep.Contacts.Count;
            var pickedIndices = new List<int>();
            var pickedSet = new HashSet<int>();
            if (totalContacts > maxContacts && !double.IsInfinity(sweep.EarliestNearContactTime)) {
                int halfCap = Math.Max(1, maxContacts / 2);
                for (int i = 0; i < totalContacts && pickedIndices.Count < halfCap; ++i) {
                    SweepContact c = sweep.Contacts[i];
                    if (c.Result.Status == CcdStatus.Collision &&
                        Math.Abs(c.Result.NearContactTime - sweep.EarliestNearContactTime) <= 1e-15) {
                        pickedIndices.Add(i);
                        pickedSet.Add(i);
                    }
                }
            }
            for (int i = 0; i < totalContacts && pickedIndices.Count < maxContacts; ++i) {
                if (pickedSet.Add(i)) pickedIndices.Add(i);
            }
            foreach (int idxC in pickedIndices) {
                SweepContact c = sweep.Contacts[idxC];
                var item = new Dictionary<string, object> {
                    ["kind"] = c.Kind == SweepContactKind.VertexTriangle ? "vf" : "ee",
                    ["first_of_a"] = c.FirstOfMeshA,
                    ["first"] = c.First,
                    ["second"] = c.Second,
                    ["status"] = c.Result.Status.ToString(),
                    ["toi"] = JsonDouble(c.Result.TimeOfImpact),
                    ["near_contact_time"] = JsonDouble(c.Result.NearContactTime),
                    ["tolerance_reached"] = JsonDouble(c.Result.ToleranceReached),
                    ["error_bound"] = JsonDouble(c.Result.ErrorBound),
                    ["iterations"] = c.Result.Iterations,
                };
                if (c.Kind == SweepContactKind.VertexTriangle) {
                    DMesh3 triMesh = c.FirstOfMeshA ? meshB : meshA;
                    Index3i tri = triMesh.GetTriangle(c.Second);
                    item["v"] = c.First;
                    item["tri"] = new[] { tri.a, tri.b, tri.c };
                } else {
                    DMesh3 m1 = c.FirstOfMeshA ? meshA : meshB;
                    DMesh3 m2 = c.FirstOfMeshA ? meshB : meshA;
                    Index2i e1 = m1.GetEdgeV(c.First);
                    Index2i e2 = m2.GetEdgeV(c.Second);
                    item["e1"] = new[] { e1.a, e1.b };
                    item["e2"] = new[] { e2.a, e2.b };
                }
                if (exactCert) {
                    item["exact_has_value"] = c.ExactTime.HasValue;
                    item["exact_is_rational"] = c.ExactTime.IsExactRational;
                    item["exact_time_lo"] = JsonDouble(c.ExactTime.TimeLo);
                    item["exact_time_hi"] = JsonDouble(c.ExactTime.TimeHi);
                    item["exact_nearest"] = JsonDouble(c.ExactTime.ToDoubleNearest());
                }
                contacts.Add(item);
            }

            var res = new Dictionary<string, object> {
                ["status"] = status.ToString(),
                ["earliest_toi"] = JsonDouble(sweep.EarliestTimeOfImpact),
                ["earliest_near_contact_time"] = JsonDouble(sweep.EarliestNearContactTime),
                ["candidate_pairs"] = sweep.CandidatePairCount,
                ["contact_count"] = totalContacts,
                ["elapsed_ms"] = sw.Elapsed.TotalMilliseconds,
                ["contacts"] = contacts,
            };
            if (exactCert) {
                res["exact_has_value"] = sweep.ExactEarliestTimeOfImpact.HasValue;
                res["exact_is_rational"] = sweep.ExactEarliestTimeOfImpact.IsExactRational;
                res["exact_time_lo"] = JsonDouble(sweep.ExactEarliestTimeOfImpact.TimeLo);
                res["exact_time_hi"] = JsonDouble(sweep.ExactEarliestTimeOfImpact.TimeHi);
                res["exact_nearest"] = JsonDouble(sweep.ExactEarliestTimeOfImpact.ToDoubleNearest());
            }
            return res;
        }

        // run-queries <in.g3q1>
        // Runs a binary batch of direct ContinuousCollision (and optionally ExactContinuousCollision) queries.
        // Binary format G3Q1:
        //   magic "G3Q1", uint32 version=1, uint32 count, uint32 flags (bit0: run_exact),
        //   float64 min_separation,
        //   followed by `count` records:
        //     uint32 kind (0=VF, 1=EE), uint32 reserved,
        //     24 float64s: s0(3), s1(3), s2(3), s3(3), e0(3), e1(3), e2(3), e3(3).
        static int CmdRunQueries(string[] args)
        {
            if (args.Length < 2) {
                Console.Error.WriteLine("usage: run-queries <in.g3q1>");
                return 2;
            }
            string inPath = args[1];
            uint count, flags;
            double minSep;
            var records = new List<(bool vf, Vector3d[] s, Vector3d[] e)>();

            using (var fs = new FileStream(inPath, FileMode.Open, FileAccess.Read, FileShare.Read))
            using (var br = new BinaryReader(fs, Encoding.ASCII, false)) {
                if (fs.Length < 24) throw new InvalidDataException("G3Q1 file too short");
                string magic = Encoding.ASCII.GetString(br.ReadBytes(4));
                uint ver = br.ReadUInt32();
                count = br.ReadUInt32();
                flags = br.ReadUInt32();
                minSep = br.ReadDouble();
                if (magic != "G3Q1" || ver != 1) throw new InvalidDataException("Invalid G3Q1 header");
                long expected = 24L + (long)count * (8L + 24L * 8L);
                if (fs.Length != expected) throw new InvalidDataException("G3Q1 file size mismatch");
                records.Capacity = (int)count;
                for (uint i = 0; i < count; ++i) {
                    uint kind = br.ReadUInt32();
                    if (kind != 0u && kind != 1u) throw new InvalidDataException("Invalid G3Q1 query kind: " + kind);
                    br.ReadUInt32(); // reserved
                    var s = new Vector3d[4];
                    var e = new Vector3d[4];
                    for (int k = 0; k < 4; ++k) s[k] = new Vector3d(br.ReadDouble(), br.ReadDouble(), br.ReadDouble());
                    for (int k = 0; k < 4; ++k) e[k] = new Vector3d(br.ReadDouble(), br.ReadDouble(), br.ReadDouble());
                    records.Add((kind == 0, s, e));
                }
            }

            bool runExact = (flags & 1u) != 0 && minSep == 0.0;
            var opts = new CcdOptions { MinSeparation = minSep };
            var results = new List<Dictionary<string, object>>((int)count);

            for (int i = 0; i < records.Count; ++i) {
                var rec = records[i];
                var sw = Stopwatch.StartNew();
                CcdResult r = rec.vf
                    ? ContinuousCollision.VertexTriangle(rec.s[0], rec.s[1], rec.s[2], rec.s[3], rec.e[0], rec.e[1], rec.e[2], rec.e[3], opts)
                    : ContinuousCollision.EdgeEdge(rec.s[0], rec.s[1], rec.s[2], rec.s[3], rec.e[0], rec.e[1], rec.e[2], rec.e[3], opts);
                sw.Stop();
                var item = new Dictionary<string, object> {
                    ["idx"] = i,
                    ["kind"] = rec.vf ? "vf" : "ee",
                    ["status"] = r.Status.ToString(),
                    ["toi"] = JsonDouble(r.TimeOfImpact),
                    ["near_contact_time"] = JsonDouble(r.NearContactTime),
                    ["tolerance_reached"] = JsonDouble(r.ToleranceReached),
                    ["error_bound"] = JsonDouble(r.ErrorBound),
                    ["iterations"] = r.Iterations,
                    ["elapsed_ms"] = sw.Elapsed.TotalMilliseconds,
                };
                if (runExact) {
                    var swE = Stopwatch.StartNew();
                    ExactCcdResult er = rec.vf
                        ? ExactContinuousCollision.VertexTriangle(rec.s[0], rec.s[1], rec.s[2], rec.s[3], rec.e[0], rec.e[1], rec.e[2], rec.e[3], 1.0)
                        : ExactContinuousCollision.EdgeEdge(rec.s[0], rec.s[1], rec.s[2], rec.s[3], rec.e[0], rec.e[1], rec.e[2], rec.e[3], 1.0);
                    swE.Stop();
                    item["exact"] = new Dictionary<string, object> {
                        ["status"] = er.Status.ToString(),
                        ["toi"] = JsonDouble(er.TimeOfImpact),
                        ["time_lo"] = JsonDouble(er.TimeLo),
                        ["time_hi"] = JsonDouble(er.TimeHi),
                        ["nearest"] = JsonDouble(er.Time.ToDoubleNearest()),
                        ["is_rational"] = er.Time.IsExactRational,
                        ["used_exact_stage"] = er.UsedExactStage,
                        ["elapsed_ms"] = swE.Elapsed.TotalMilliseconds,
                    };
                }
                results.Add(item);
            }

            EmitJson(new Dictionary<string, object> {
                ["ok"] = true,
                ["count"] = records.Count,
                ["min_sep"] = minSep,
                ["results"] = results,
            });
            return 0;
        }

        sealed class G3ccScene
        {
            public Vector3d[] StartA, EndA, StartB, EndB;
            public int[] TrisA, TrisB;
        }

        static G3ccScene ReadG3cc(string path)
        {
            using (var fs = new FileStream(path, FileMode.Open, FileAccess.Read, FileShare.Read))
            using (var br = new BinaryReader(fs, Encoding.ASCII, false)) {
                if (fs.Length < 40) throw new InvalidDataException("G3CC file too short");
                string magic = Encoding.ASCII.GetString(br.ReadBytes(4));
                uint ver = br.ReadUInt32();
                uint nVa = br.ReadUInt32();
                uint nTa = br.ReadUInt32();
                uint nEa = br.ReadUInt32();
                uint nVb = br.ReadUInt32();
                uint nTb = br.ReadUInt32();
                uint nEb = br.ReadUInt32();
                br.ReadUInt64(); // reserved
                if (magic != "G3CC" || ver != 1) throw new InvalidDataException("Invalid G3CC header");
                long expected = 40L
                    + ((long)nVa + nVb) * 6L * 8L
                    + ((long)nTa + nTb) * 3L * 4L
                    + ((long)nEa + nEb) * 2L * 4L;
                if (fs.Length != expected) throw new InvalidDataException("G3CC file size mismatch");

                var sc = new G3ccScene();
                sc.StartA = ReadVecs(br, nVa);
                sc.EndA = ReadVecs(br, nVa);
                sc.TrisA = ReadInts(br, (long)nTa * 3L, nVa);
                SkipBytes(br, (long)nEa * 8L);
                sc.StartB = ReadVecs(br, nVb);
                sc.EndB = ReadVecs(br, nVb);
                sc.TrisB = ReadInts(br, (long)nTb * 3L, nVb);
                SkipBytes(br, (long)nEb * 8L);
                return sc;
            }
        }

        static Vector3d[] ReadVecs(BinaryReader br, uint n)
        {
            var arr = new Vector3d[n];
            for (uint i = 0; i < n; ++i) {
                double x = br.ReadDouble(), y = br.ReadDouble(), z = br.ReadDouble();
                arr[i] = new Vector3d(x, y, z);
            }
            return arr;
        }

        static int[] ReadInts(BinaryReader br, long count, uint maxV)
        {
            if (count < 0 || count > int.MaxValue) throw new InvalidDataException("Index array length overflow");
            int n = (int)count;
            var arr = new int[n];
            for (int i = 0; i < n; ++i) {
                int v = br.ReadInt32();
                if (v < 0 || (uint)v >= maxV) throw new InvalidDataException("Triangle index out of range");
                arr[i] = v;
            }
            return arr;
        }

        static void SkipBytes(BinaryReader br, long n)
        {
            if (n > 0) br.BaseStream.Seek(n, SeekOrigin.Current);
        }

        static DMesh3 BuildMesh(Vector3d[] verts, int[] tris)
        {
            var m = new DMesh3(MeshComponents.None);
            for (int i = 0; i < verts.Length; ++i) {
                int vid = m.AppendVertex(verts[i]);
                if (vid != i) throw new InvalidOperationException("Unexpected non-contiguous vertex ID");
            }
            int nT = tris.Length / 3;
            for (int t = 0; t < nT; ++t) {
                int tid = m.AppendTriangle(tris[3 * t], tris[3 * t + 1], tris[3 * t + 2]);
                if (tid != t) throw new InvalidOperationException("AppendTriangle failed or non-contiguous at t=" + t + " (got " + tid + ")");
            }
            return m;
        }

        static bool IsFinite(Vector3d v)
        {
            return !double.IsNaN(v.x) && !double.IsInfinity(v.x)
                && !double.IsNaN(v.y) && !double.IsInfinity(v.y)
                && !double.IsNaN(v.z) && !double.IsInfinity(v.z);
        }

        static object JsonDouble(double v)
        {
            if (double.IsNaN(v)) return "NaN";
            if (double.IsPositiveInfinity(v)) return "Inf";
            if (double.IsNegativeInfinity(v)) return "-Inf";
            return v;
        }

        static void EmitJson(Dictionary<string, object> obj)
        {
            Console.WriteLine(JsonSerializer.Serialize(obj));
        }
    }
}
