// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Text.Json;
using g3;

namespace g3cli.Sculptor
{
    /// <summary>
    /// Shared limits and strict JSON argument validators for the sculptor session model, CLI, and MCP tools.
    /// Every violation throws <see cref="CommandException"/> with <see cref="ResultCodes.InvalidArguments"/>
    /// naming the offending parameter path before any geometry or session file is mutated.
    /// </summary>
    public static class SculptLimits
    {
        public const int SchemaVersion = 1;
        public const int FixedSeed = 31337;

        public const int DefaultMaxOps = 64;
        public const int HardMaxOps = 256;

        public const int DefaultMaxTriangles = 200_000;
        public const int HardMaxTriangles = 1_000_000;

        public const int DefaultMcpMaxPieces = 2_000_000;
        public const int HardMaxPieces = 10_000_000;

        public const int MaxPrimitiveSegments = 128;
        public const int MaxSphereSegments = 64;
        public const int MaxPolygonVertices = 256;
        public const int MaxChamferEdges = 256;
        public const int MaxLabelLength = 128;
        public const long MaxSessionBytes = 4L * 1024 * 1024;
        public const int MaxJsonTextBytes = 256 * 1024;

        public const int DefaultRenderSize = 1024;
        public const int MinRenderSize = 128;
        public const int MaxRenderSize = 2048;

        public const int DefaultWallMaxTriangles = 20_000;
        public const int HardWallMaxTriangles = 100_000;
    }

    public static class SculptValidation
    {
        public static JsonDocument ParseJsonObjectText(string text, string paramName, out JsonElement root)
        {
            if (string.IsNullOrWhiteSpace(text))
                throw Invalid($"'{paramName}' must be a non-empty JSON object");
            if (text.Length > SculptLimits.MaxJsonTextBytes)
                throw Invalid($"'{paramName}' exceeds maximum JSON length of {SculptLimits.MaxJsonTextBytes} characters");
            JsonDocument doc;
            try {
                doc = JsonDocument.Parse(text, new JsonDocumentOptions { MaxDepth = 32 });
            } catch (JsonException e) {
                throw Invalid($"'{paramName}' is not valid JSON: {e.Message}");
            }
            if (doc.RootElement.ValueKind != JsonValueKind.Object) {
                doc.Dispose();
                throw Invalid($"'{paramName}' must be a JSON object");
            }
            root = doc.RootElement;
            return doc;
        }

        public static void RequireObject(JsonElement el, string path)
        {
            if (el.ValueKind != JsonValueKind.Object)
                throw Invalid($"'{path}' must be a JSON object");
        }

        public static void RejectUnknownKeys(JsonElement obj, string path, IReadOnlyCollection<string> allowed)
        {
            foreach (JsonProperty prop in obj.EnumerateObject()) {
                if (!allowed.Contains(prop.Name, StringComparer.Ordinal))
                    throw Invalid($"unknown property '{prop.Name}' in '{path}'");
            }
        }

        public static bool TryGetFiniteDouble(JsonElement obj, string key, string path, out double value)
        {
            value = 0;
            if (!obj.TryGetProperty(key, out JsonElement el) || el.ValueKind == JsonValueKind.Null)
                return false;
            if (el.ValueKind != JsonValueKind.Number || !el.TryGetDouble(out value) || !double.IsFinite(value))
                throw Invalid($"'{path}.{key}' must be a finite number");
            return true;
        }

        public static double RequireFiniteDouble(JsonElement obj, string key, string path)
        {
            if (!TryGetFiniteDouble(obj, key, path, out double value))
                throw Invalid($"missing required finite number '{path}.{key}'");
            return value;
        }

        public static double RequirePositiveDouble(JsonElement obj, string key, string path)
        {
            double value = RequireFiniteDouble(obj, key, path);
            if (!(value > 0))
                throw Invalid($"'{path}.{key}' must be > 0");
            return value;
        }

        public static double GetPositiveDoubleOrDefault(JsonElement obj, string key, string path, double defaultValue)
        {
            if (!TryGetFiniteDouble(obj, key, path, out double value))
                return defaultValue;
            if (!(value > 0))
                throw Invalid($"'{path}.{key}' must be > 0");
            return value;
        }

        public static double GetNonNegativeDoubleOrDefault(JsonElement obj, string key, string path, double defaultValue)
        {
            if (!TryGetFiniteDouble(obj, key, path, out double value))
                return defaultValue;
            if (!(value >= 0))
                throw Invalid($"'{path}.{key}' must be >= 0");
            return value;
        }

        public static bool TryGetInt(JsonElement obj, string key, string path, out int value)
        {
            value = 0;
            if (!obj.TryGetProperty(key, out JsonElement el) || el.ValueKind == JsonValueKind.Null)
                return false;
            if (el.ValueKind != JsonValueKind.Number || !el.TryGetInt32(out value))
                throw Invalid($"'{path}.{key}' must be a 32-bit integer");
            return true;
        }

        public static int GetIntInRangeOrDefault(JsonElement obj, string key, string path, int defaultValue, int min, int max)
        {
            if (!TryGetInt(obj, key, path, out int value))
                return defaultValue;
            if (value < min || value > max)
                throw Invalid($"'{path}.{key}' must be an integer in [{min}, {max}], got {value}");
            return value;
        }

        public static bool TryGetBool(JsonElement obj, string key, string path, out bool value)
        {
            value = false;
            if (!obj.TryGetProperty(key, out JsonElement el) || el.ValueKind == JsonValueKind.Null)
                return false;
            if (el.ValueKind == JsonValueKind.True) {
                value = true;
                return true;
            }
            if (el.ValueKind == JsonValueKind.False) {
                value = false;
                return true;
            }
            throw Invalid($"'{path}.{key}' must be a boolean");
        }

        public static bool GetBoolOrDefault(JsonElement obj, string key, string path, bool defaultValue)
        {
            return TryGetBool(obj, key, path, out bool value) ? value : defaultValue;
        }

        public static bool TryGetString(JsonElement obj, string key, string path, out string value)
        {
            value = null;
            if (!obj.TryGetProperty(key, out JsonElement el) || el.ValueKind == JsonValueKind.Null)
                return false;
            if (el.ValueKind != JsonValueKind.String)
                throw Invalid($"'{path}.{key}' must be a string");
            value = el.GetString();
            return true;
        }

        public static string RequireString(JsonElement obj, string key, string path)
        {
            if (!TryGetString(obj, key, path, out string value) || string.IsNullOrWhiteSpace(value))
                throw Invalid($"missing required non-empty string '{path}.{key}'");
            return value;
        }

        public static string RequireEnum(JsonElement obj, string key, string path, IReadOnlyCollection<string> allowed)
        {
            string value = RequireString(obj, key, path);
            if (!allowed.Contains(value, StringComparer.Ordinal))
                throw Invalid($"'{path}.{key}' must be one of [{string.Join(", ", allowed)}], got '{value}'");
            return value;
        }

        public static string GetEnumOrDefault(JsonElement obj, string key, string path, string defaultValue, IReadOnlyCollection<string> allowed)
        {
            if (!TryGetString(obj, key, path, out string value))
                return defaultValue;
            if (!allowed.Contains(value, StringComparer.Ordinal))
                throw Invalid($"'{path}.{key}' must be one of [{string.Join(", ", allowed)}], got '{value}'");
            return value;
        }

        public static Vector3d GetVec3OrDefault(JsonElement obj, string key, string path, Vector3d defaultValue)
        {
            if (!obj.TryGetProperty(key, out JsonElement el) || el.ValueKind == JsonValueKind.Null)
                return defaultValue;
            return ParseVec3(el, $"{path}.{key}");
        }

        public static Vector3d RequireVec3(JsonElement obj, string key, string path)
        {
            if (!obj.TryGetProperty(key, out JsonElement el) || el.ValueKind == JsonValueKind.Null)
                throw Invalid($"missing required 3-element vector '{path}.{key}'");
            return ParseVec3(el, $"{path}.{key}");
        }

        public static Vector3d ParseVec3(JsonElement el, string path)
        {
            if (el.ValueKind != JsonValueKind.Array || el.GetArrayLength() != 3)
                throw Invalid($"'{path}' must be an array of 3 finite numbers");
            double[] vals = new double[3];
            for (int i = 0; i < 3; ++i) {
                JsonElement item = el[i];
                if (item.ValueKind != JsonValueKind.Number || !item.TryGetDouble(out vals[i]) || !double.IsFinite(vals[i]))
                    throw Invalid($"'{path}[{i}]' must be a finite number");
            }
            return new Vector3d(vals[0], vals[1], vals[2]);
        }

        public static Vector3d GetPositiveScaleOrDefault(JsonElement obj, string key, string path, Vector3d defaultValue)
        {
            if (!obj.TryGetProperty(key, out JsonElement el) || el.ValueKind == JsonValueKind.Null)
                return defaultValue;
            if (el.ValueKind == JsonValueKind.Number) {
                if (!el.TryGetDouble(out double s) || !double.IsFinite(s) || !(s > 0))
                    throw Invalid($"'{path}.{key}' must be a finite number > 0 (use 'mirror' for reflections)");
                return new Vector3d(s, s, s);
            }
            Vector3d v = ParseVec3(el, $"{path}.{key}");
            if (!(v.x > 0 && v.y > 0 && v.z > 0))
                throw Invalid($"'{path}.{key}' components must all be > 0 (use 'mirror' for reflections)");
            return v;
        }

        public static List<Vector2d> RequireVec2List(JsonElement obj, string key, string path, int minCount, int maxCount)
        {
            if (!obj.TryGetProperty(key, out JsonElement el) || el.ValueKind != JsonValueKind.Array)
                throw Invalid($"missing required array '{path}.{key}'");
            int n = el.GetArrayLength();
            if (n < minCount || n > maxCount)
                throw Invalid($"'{path}.{key}' must have between {minCount} and {maxCount} points, got {n}");
            var pts = new List<Vector2d>(n);
            for (int i = 0; i < n; ++i) {
                JsonElement item = el[i];
                if (item.ValueKind != JsonValueKind.Array || item.GetArrayLength() != 2)
                    throw Invalid($"'{path}.{key}[{i}]' must be an array of 2 finite numbers");
                if (item[0].ValueKind != JsonValueKind.Number || !item[0].TryGetDouble(out double x) || !double.IsFinite(x)
                    || item[1].ValueKind != JsonValueKind.Number || !item[1].TryGetDouble(out double y) || !double.IsFinite(y))
                    throw Invalid($"'{path}.{key}[{i}]' must contain finite numbers");
                pts.Add(new Vector2d(x, y));
            }
            return pts;
        }

        public static string ValidateLabel(string label, string paramName)
        {
            if (label == null)
                return null;
            if (label.Length > SculptLimits.MaxLabelLength)
                throw Invalid($"'{paramName}' exceeds maximum length of {SculptLimits.MaxLabelLength} characters");
            return label;
        }

        public static string ValidatePath(string path, string paramName, bool requireWithinWorkingDir, string workingDirOverride = null)
        {
            if (string.IsNullOrWhiteSpace(path))
                throw Invalid($"'{paramName}' must be a non-empty path");
            if (path.IndexOf('\0') >= 0)
                throw Invalid($"'{paramName}' contains a null character");
            string baseDir = string.IsNullOrEmpty(workingDirOverride) ? Environment.CurrentDirectory : workingDirOverride;
            if (requireWithinWorkingDir) {
                if (Path.IsPathRooted(path) || path.StartsWith("/", StringComparison.Ordinal) || path.StartsWith("\\", StringComparison.Ordinal)
                    || (path.Length >= 2 && char.IsLetter(path[0]) && path[1] == ':'))
                    throw Invalid($"'{paramName}' must be a relative path within the server working directory (absolute paths rejected)");
                string[] segments = path.Split(new[] { '/', '\\' }, StringSplitOptions.RemoveEmptyEntries);
                foreach (string seg in segments) {
                    if (seg == "..")
                        throw Invalid($"'{paramName}' must not contain '..' path traversal segments");
                }
            }
            string full;
            try {
                full = Path.GetFullPath(Path.IsPathRooted(path) ? path : Path.Combine(baseDir, path));
            } catch (Exception e) {
                throw Invalid($"'{paramName}' is not a valid path: {e.Message}");
            }
            if (requireWithinWorkingDir) {
                string realRoot = ResolveRealPath(Path.GetFullPath(baseDir), paramName);
                string realTarget = ResolveRealPath(full, paramName);
                if (!IsPathWithin(realTarget, realRoot))
                    throw Invalid($"'{paramName}' must stay within the server working directory");
            }
            return full;
        }

        static bool IsPathWithin(string candidate, string root)
        {
            StringComparison cmp = OperatingSystem.IsWindows() ? StringComparison.OrdinalIgnoreCase : StringComparison.Ordinal;
            string normRoot = root.TrimEnd(Path.DirectorySeparatorChar);
            string normRootSep = normRoot + Path.DirectorySeparatorChar;
            return string.Equals(candidate, normRoot, cmp) || candidate.StartsWith(normRootSep, cmp);
        }

        /// <summary>
        /// Resolves symbolic links along the longest existing prefix (including dangling final links),
        /// bounded against symlink loops, and re-appends any non-existent trailing segments.
        /// </summary>
        static string ResolveRealPath(string absolutePath, string paramName)
        {
            string current = Path.GetFullPath(absolutePath);
            for (int depth = 0; depth < 32; ++depth) {
                var tail = new Stack<string>();
                string probe = current;
                while (true) {
                    bool isFileOrLink = File.Exists(probe);
                    bool isDirOrLink = Directory.Exists(probe);
                    string linkTarget = null;
                    try {
                        var fi = new FileInfo(probe);
                        if (fi.LinkTarget != null) {
                            FileSystemInfo resolved = fi.ResolveLinkTarget(returnFinalTarget: true);
                            linkTarget = resolved != null ? resolved.FullName : Path.GetFullPath(Path.Combine(Path.GetDirectoryName(probe) ?? DirectoryRootPrefix(), fi.LinkTarget));
                        } else {
                            var di = new DirectoryInfo(probe);
                            if (di.LinkTarget != null) {
                                FileSystemInfo resolved = di.ResolveLinkTarget(returnFinalTarget: true);
                                linkTarget = resolved != null ? resolved.FullName : Path.GetFullPath(Path.Combine(Path.GetDirectoryName(probe) ?? DirectoryRootPrefix(), di.LinkTarget));
                            }
                        }
                    } catch (IOException) {
                        throw Invalid($"'{paramName}' could not resolve symbolic link");
                    }

                    if (linkTarget != null) {
                        current = tail.Count == 0 ? Path.GetFullPath(linkTarget) : Path.GetFullPath(Path.Combine(new[] { linkTarget }.Concat(tail).ToArray()));
                        break;
                    }
                    if (isFileOrLink || isDirOrLink)
                        return current;

                    string parent = Path.GetDirectoryName(probe);
                    if (string.IsNullOrEmpty(parent) || string.Equals(parent, probe, StringComparison.Ordinal))
                        return current;
                    tail.Push(Path.GetFileName(probe));
                    probe = parent;
                }
            }
            throw Invalid($"'{paramName}' exceeds maximum symbolic link resolution depth");
        }

        static string DirectoryRootPrefix() => Path.DirectorySeparatorChar.ToString();

        public static CommandException Invalid(string message)
        {
            return new CommandException(ResultCodes.InvalidArguments, message);
        }
    }
}
