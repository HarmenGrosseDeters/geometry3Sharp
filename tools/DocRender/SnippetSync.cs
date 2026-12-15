// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.IO;
using System.Text;
using System.Text.RegularExpressions;

namespace DocRender
{
    /// <summary>
    /// Extracts named C# snippet blocks (`// &lt;snippet:id&gt;` ... `// &lt;/snippet:id&gt;`) from compiled
    /// files under `docs/examples/` and synchronizes or checks `<!-- snippet: File.cs#id -->` blocks in Markdown.
    /// </summary>
    public static class SnippetSync
    {
        static readonly Regex StartTag = new Regex(@"^\s*//\s*<snippet:([A-Za-z0-9_.-]+)>\s*$", RegexOptions.Compiled);
        static readonly Regex EndTag = new Regex(@"^\s*//\s*</snippet:([A-Za-z0-9_.-]+)>\s*$", RegexOptions.Compiled);
        static readonly Regex AnyCSharpFence = new Regex(
            @"^\s*(?:`{3,}|~{3,})\s*(?:csharp|cs|c#)(?=\s|$)",
            RegexOptions.Compiled | RegexOptions.IgnoreCase | RegexOptions.Multiline);
        static readonly Regex MdSnippetBlock = new Regex(
            @"(<!--\s*snippet:\s*([A-Za-z0-9_./-]+\.cs)#([A-Za-z0-9_.-]+)\s*-->\r?\n)```csharp\r?\n([\s\S]*?)```\r?\n(<!--\s*/snippet\s*-->)",
            RegexOptions.Compiled);

        public static Dictionary<string, string> LoadSnippets(string examplesDir)
        {
            var snippets = new Dictionary<string, string>(StringComparer.Ordinal);
            foreach (string file in Directory.GetFiles(examplesDir, "*.cs", SearchOption.AllDirectories)) {
                string fileName = Path.GetRelativePath(examplesDir, file).Replace('\\', '/');
                string[] lines = File.ReadAllLines(file);
                string openId = null;
                var body = new List<string>();
                for (int i = 0; i < lines.Length; ++i) {
                    string line = lines[i];
                    Match sm = StartTag.Match(line);
                    if (sm.Success) {
                        if (openId != null)
                            throw new InvalidOperationException($"{fileName}:{i + 1}: nested snippet '{sm.Groups[1].Value}' inside '{openId}'.");
                        openId = sm.Groups[1].Value;
                        body.Clear();
                        continue;
                    }
                    Match em = EndTag.Match(line);
                    if (em.Success) {
                        if (openId == null)
                            throw new InvalidOperationException($"{fileName}:{i + 1}: unmatched </snippet:{em.Groups[1].Value}>.");
                        if (em.Groups[1].Value != openId)
                            throw new InvalidOperationException($"{fileName}:{i + 1}: expected </snippet:{openId}>, got </snippet:{em.Groups[1].Value}>.");
                        string key = fileName + "#" + openId;
                        if (snippets.ContainsKey(key))
                            throw new InvalidOperationException($"{fileName}:{i + 1}: duplicate snippet key '{key}'.");
                        snippets[key] = Dedent(body);
                        openId = null;
                        body.Clear();
                        continue;
                    }
                    if (openId != null)
                        body.Add(line);
                }
                if (openId != null)
                    throw new InvalidOperationException($"{fileName}: unclosed snippet '{openId}'.");
            }
            return snippets;
        }

        static string Dedent(List<string> lines)
        {
            int start = 0;
            while (start < lines.Count && string.IsNullOrWhiteSpace(lines[start]))
                ++start;
            int end = lines.Count - 1;
            while (end >= start && string.IsNullOrWhiteSpace(lines[end]))
                --end;
            if (start > end)
                return "";

            int minIndent = int.MaxValue;
            for (int i = start; i <= end; ++i) {
                string s = lines[i];
                if (string.IsNullOrWhiteSpace(s)) continue;
                int indent = 0;
                while (indent < s.Length && s[indent] == ' ')
                    ++indent;
                if (indent < minIndent) minIndent = indent;
            }
            if (minIndent == int.MaxValue) minIndent = 0;

            var sb = new StringBuilder();
            for (int i = start; i <= end; ++i) {
                string s = lines[i];
                if (string.IsNullOrWhiteSpace(s))
                    sb.Append('\n');
                else
                    sb.Append(s.Substring(minIndent).TrimEnd()).Append('\n');
            }
            return sb.ToString();
        }

        public static int Sync(string examplesDir, IReadOnlyList<string> markdownFiles)
        {
            Dictionary<string, string> snippets = LoadSnippets(examplesDir);
            int updated = 0;
            foreach (string md in markdownFiles) {
                string orig = File.ReadAllText(md);
                string replaced = MdSnippetBlock.Replace(orig, m => {
                    string key = m.Groups[2].Value + "#" + m.Groups[3].Value;
                    if (!snippets.TryGetValue(key, out string code))
                        throw new InvalidOperationException($"{md}: missing snippet '{key}'.");
                    string nl = m.Groups[1].Value.EndsWith("\r\n", StringComparison.Ordinal) ? "\r\n" : "\n";
                    string formattedCode = nl == "\r\n" ? code.Replace("\n", "\r\n") : code;
                    return m.Groups[1].Value + "```csharp" + nl + formattedCode + "```" + nl + m.Groups[5].Value;
                });
                if (!string.Equals(orig, replaced, StringComparison.Ordinal)) {
                    File.WriteAllText(md, replaced, new UTF8Encoding(false));
                    updated++;
                    Console.WriteLine($"synced {md}");
                }
            }
            return updated;
        }

        public static List<string> Check(string examplesDir, IReadOnlyList<string> markdownFiles)
        {
            Dictionary<string, string> snippets = LoadSnippets(examplesDir);
            var errors = new List<string>();
            foreach (string md in markdownFiles) {
                string text = File.ReadAllText(md);
                int fenceCount = AnyCSharpFence.Matches(text).Count;
                MatchCollection matches = MdSnippetBlock.Matches(text);
                if (matches.Count != fenceCount) {
                    errors.Add($"{md}: found {fenceCount} C# code fence(s), but only {matches.Count} are inside <!-- snippet: File.cs#id --> blocks.");
                }
                foreach (Match m in matches) {
                    string key = m.Groups[2].Value + "#" + m.Groups[3].Value;
                    if (!snippets.TryGetValue(key, out string expected)) {
                        errors.Add($"{md}: missing snippet '{key}'.");
                        continue;
                    }
                    string actual = m.Groups[4].Value.Replace("\r\n", "\n");
                    if (!string.Equals(actual, expected, StringComparison.Ordinal))
                        errors.Add($"{md}: snippet '{key}' differs from {m.Groups[2].Value} (re-run --sync-snippets).");
                }
            }
            return errors;
        }
    }
}
