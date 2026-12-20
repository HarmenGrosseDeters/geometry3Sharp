// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Security.Cryptography;
using System.Text;
using System.Text.Json;
using System.Text.Json.Nodes;
using System.Threading;
using g3;

namespace g3cli.Sculptor
{
    public sealed class SculptReplayResult
    {
        public DMesh3 Mesh;
        public SculptMetrics Metrics;
        public List<SculptStepOutcome> Steps = new List<SculptStepOutcome>();
        public bool AllExact;
        public int BandCertifiedCount;
    }

    /// <summary>
    /// Versioned JSON op-log session for deterministic sculpting replay.
    /// The JSON file is the sole source of truth and is always written atomically.
    /// </summary>
    public sealed class SculptSession
    {
        public int SchemaVersion = SculptLimits.SchemaVersion;
        public string SessionId;
        public string Name;
        public int MaxOps = SculptLimits.DefaultMaxOps;
        public int MaxTriangles = SculptLimits.DefaultMaxTriangles;
        public SculptPrimitiveSpec StartStock;
        public List<SculptOp> Ops = new List<SculptOp>();

        static readonly string[] RootKeys = {
            "schema_version", "session_id", "name", "max_ops", "max_triangles", "start_stock", "ops"
        };

        public static SculptSession Create(SculptPrimitiveSpec stock, string name, int maxOps, int maxTriangles)
        {
            if (maxOps < 1 || maxOps > SculptLimits.HardMaxOps)
                throw SculptValidation.Invalid($"'max_ops' must be in [1, {SculptLimits.HardMaxOps}], got {maxOps}");
            if (maxTriangles < 12 || maxTriangles > SculptLimits.HardMaxTriangles)
                throw SculptValidation.Invalid($"'max_triangles' must be in [12, {SculptLimits.HardMaxTriangles}], got {maxTriangles}");
            name = SculptValidation.ValidateLabel(name, "name");

            var session = new SculptSession {
                SchemaVersion = SculptLimits.SchemaVersion,
                SessionId = "sculpt_" + ComputeShortHash(stock.ToJson().ToJsonString(Cli.Compact) + "|" + (name ?? "")),
                Name = name,
                MaxOps = maxOps,
                MaxTriangles = maxTriangles,
                StartStock = stock,
                Ops = new List<SculptOp>()
            };
            return session;
        }

        public string NextOpId()
        {
            int nextNum = Ops.Count + 1;
            return "op_" + nextNum.ToString("D3", CultureInfo.InvariantCulture);
        }

        public JsonObject ToJson()
        {
            var opsArr = new JsonArray();
            foreach (SculptOp op in Ops)
                opsArr.Add(op.ToJson());

            var o = new JsonObject {
                ["schema_version"] = SchemaVersion,
                ["session_id"] = SessionId
            };
            if (!string.IsNullOrEmpty(Name))
                o["name"] = Name;
            o["max_ops"] = MaxOps;
            o["max_triangles"] = MaxTriangles;
            o["start_stock"] = StartStock.ToJson();
            o["ops"] = opsArr;
            return o;
        }

        public string ToCanonicalJsonString(bool indented = true)
        {
            return ToJson().ToJsonString(indented ? Cli.Indented : Cli.Compact);
        }

        public string LogSha256()
        {
            return ComputeSha256Hex(Encoding.UTF8.GetBytes(ToCanonicalJsonString(indented: false)));
        }

        public static SculptSession Load(string path, long maxBytes = SculptLimits.MaxSessionBytes)
        {
            if (!File.Exists(path))
                throw new CommandException(ResultCodes.ReadError, $"session file not found: {path}");

            byte[] bytes;
            try {
                using var fs = new FileStream(path, FileMode.Open, FileAccess.Read, FileShare.Read);
                using var ms = new MemoryStream();
                byte[] buffer = new byte[16384];
                long total = 0;
                int read;
                while ((read = fs.Read(buffer, 0, buffer.Length)) > 0) {
                    total += read;
                    if (total > maxBytes)
                        throw new CommandException(ResultCodes.PolicyRefused,
                            $"session file exceeds maximum size of {maxBytes} bytes");
                    ms.Write(buffer, 0, read);
                }
                bytes = ms.ToArray();
            } catch (CommandException) {
                throw;
            } catch (Exception e) {
                throw new CommandException(ResultCodes.ReadError, $"cannot read session file '{path}': {e.Message}");
            }

            JsonDocument doc;
            try {
                doc = JsonDocument.Parse(bytes, new JsonDocumentOptions { MaxDepth = 32 });
            } catch (JsonException e) {
                throw new CommandException(ResultCodes.ReadError, $"invalid session JSON in '{path}': {e.Message}");
            }

            using (doc) {
                JsonElement root = doc.RootElement;
                SculptValidation.RequireObject(root, "session");
                SculptValidation.RejectUnknownKeys(root, "session", RootKeys);

                int schema = SculptValidation.GetIntInRangeOrDefault(root, "schema_version", "session", -1, 1, 1);
                if (schema != SculptLimits.SchemaVersion)
                    throw SculptValidation.Invalid($"unsupported session schema_version {schema} (expected {SculptLimits.SchemaVersion})");

                string sessionId = SculptValidation.RequireString(root, "session_id", "session");
                SculptValidation.TryGetString(root, "name", "session", out string name);
                name = SculptValidation.ValidateLabel(name, "session.name");

                int maxOps = SculptValidation.GetIntInRangeOrDefault(root, "max_ops", "session", SculptLimits.DefaultMaxOps, 1, SculptLimits.HardMaxOps);
                int maxTris = SculptValidation.GetIntInRangeOrDefault(root, "max_triangles", "session", SculptLimits.DefaultMaxTriangles, 12, SculptLimits.HardMaxTriangles);

                if (!root.TryGetProperty("start_stock", out JsonElement stockEl))
                    throw SculptValidation.Invalid("missing required object 'session.start_stock'");
                SculptPrimitiveSpec stock = SculptPrimitiveSpec.Parse(stockEl, "session.start_stock", maxTris);

                if (!root.TryGetProperty("ops", out JsonElement opsEl) || opsEl.ValueKind != JsonValueKind.Array)
                    throw SculptValidation.Invalid("missing required array 'session.ops'");
                if (opsEl.GetArrayLength() > maxOps)
                    throw new CommandException(ResultCodes.PolicyRefused,
                        $"session contains {opsEl.GetArrayLength()} ops, exceeding max_ops ({maxOps})");

                var ops = new List<SculptOp>(opsEl.GetArrayLength());
                for (int i = 0; i < opsEl.GetArrayLength(); ++i)
                    ops.Add(SculptOp.ParseFromLog(opsEl[i], $"session.ops[{i}]", maxTris));

                return new SculptSession {
                    SchemaVersion = schema,
                    SessionId = sessionId,
                    Name = name,
                    MaxOps = maxOps,
                    MaxTriangles = maxTris,
                    StartStock = stock,
                    Ops = ops
                };
            }
        }

        public void SaveAtomic(string path)
        {
            string full = Path.GetFullPath(path);
            string dir = Path.GetDirectoryName(full);
            if (string.IsNullOrEmpty(dir) || !Directory.Exists(dir))
                throw new CommandException(ResultCodes.WriteError, $"cannot write session '{path}': directory does not exist");

            string tmp = Path.Combine(dir, $".{Path.GetFileName(full)}.{Guid.NewGuid():N}.tmp");
            byte[] payload = Encoding.UTF8.GetBytes(ToCanonicalJsonString(indented: true) + "\n");
            if (payload.Length > SculptLimits.MaxSessionBytes)
                throw new CommandException(ResultCodes.PolicyRefused,
                    $"session JSON ({payload.Length} bytes) exceeds maximum size of {SculptLimits.MaxSessionBytes} bytes");
            try {
                File.WriteAllBytes(tmp, payload);
                File.Move(tmp, full, overwrite: true);
            } catch (Exception e) {
                try { if (File.Exists(tmp)) File.Delete(tmp); } catch { }
                throw new CommandException(ResultCodes.WriteError, $"cannot write session '{path}': {e.Message}");
            }
        }

        public SculptReplayResult Replay(CancellationToken ct, int? overrideMaxTriangles = null, int defaultMaxPieces = 0)
        {
            int maxTris = overrideMaxTriangles.HasValue ? Math.Min(MaxTriangles, overrideMaxTriangles.Value) : MaxTriangles;
            DMesh3 current = StartStock.Build(maxTris);
            if (current.TriangleCount > maxTris)
                throw new CommandException(ResultCodes.PolicyRefused,
                    $"start_stock produced {current.TriangleCount} triangles, exceeding max_triangles ({maxTris})");
            SculptMetrics metrics = SculptOps.ComputeMetrics(current, ct);
            if (!metrics.Clean)
                throw new CommandException(ResultCodes.OperationFailed,
                    $"start_stock is not clean ({metrics.NotCleanReason})");

            var result = new SculptReplayResult {
                Mesh = current,
                Metrics = metrics,
                AllExact = true,
                BandCertifiedCount = 0
            };

            for (int i = 0; i < Ops.Count; ++i) {
                ct.ThrowIfCancellationRequested();
                SculptStepOutcome step = SculptOps.Execute(current, metrics, Ops[i], i, maxTris, ct, defaultMaxPieces);
                current = step.Mesh;
                metrics = step.Metrics;
                result.Steps.Add(step);
                if (step.Exactness != SculptExactness.Exact) {
                    result.AllExact = false;
                    result.BandCertifiedCount++;
                }
            }

            result.Mesh = current;
            result.Metrics = metrics;
            return result;
        }

        public static string Sha256File(string path)
        {
            return ComputeSha256Hex(File.ReadAllBytes(path));
        }

        static string ComputeSha256Hex(byte[] data)
        {
            byte[] hash = SHA256.HashData(data);
            return Convert.ToHexString(hash).ToLowerInvariant();
        }

        static string ComputeShortHash(string input)
        {
            return ComputeSha256Hex(Encoding.UTF8.GetBytes(input)).Substring(0, 12);
        }
    }
}
