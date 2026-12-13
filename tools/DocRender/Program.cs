// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Reflection;

namespace DocRender
{
    public interface IDocRenderScene
    {
        string Name { get; }
        void Render(string repoRoot);
    }

    internal static class Program
    {
        static int Main(string[] args)
        {
            string repoRoot = FindRepoRoot();
            var scenes = Assembly.GetExecutingAssembly()
                .GetTypes()
                .Where(t => !t.IsAbstract && typeof(IDocRenderScene).IsAssignableFrom(t))
                .Select(t => (IDocRenderScene)Activator.CreateInstance(t))
                .OrderBy(s => s.Name, StringComparer.Ordinal)
                .ToList();

            if (args.Length == 0 || args[0] == "--list") {
                foreach (IDocRenderScene s in scenes)
                    Console.WriteLine(s.Name);
                return 0;
            }

            if (args[0] == "--render") {
                string target = args.Length > 1 ? args[1] : "all";
                int ran = 0;
                foreach (IDocRenderScene s in scenes) {
                    if (target == "all" || string.Equals(s.Name, target, StringComparison.Ordinal)) {
                        s.Render(repoRoot);
                        Console.WriteLine("rendered " + s.Name);
                        ran++;
                    }
                }
                if (ran == 0) {
                    Console.Error.WriteLine($"Unknown render scene '{target}'.");
                    return 2;
                }
                return 0;
            }

            string examplesDir = Path.Combine(repoRoot, "docs", "examples");
            if (args[0] == "--sync-snippets") {
                List<string> files = ResolveMarkdownTargets(repoRoot, args.Skip(1).ToArray());
                int count = SnippetSync.Sync(examplesDir, files);
                Console.WriteLine($"sync complete ({count} file(s) updated).");
                return 0;
            }

            if (args[0] == "--check-snippets") {
                List<string> files = ResolveMarkdownTargets(repoRoot, args.Skip(1).ToArray());
                List<string> errs = SnippetSync.Check(examplesDir, files);
                if (errs.Count > 0) {
                    foreach (string e in errs)
                        Console.Error.WriteLine("ERROR: " + e);
                    return 1;
                }
                Console.WriteLine($"check-snippets OK ({files.Count} file(s)).");
                return 0;
            }

            Console.Error.WriteLine("Usage: DocRender --list | --render <all|name> | --sync-snippets <md...> | --check-snippets <md...>");
            return 2;
        }

        static List<string> ResolveMarkdownTargets(string repoRoot, string[] args)
        {
            var outList = new List<string>();
            foreach (string a in args) {
                string p = Path.IsPathRooted(a) ? a : Path.Combine(repoRoot, a);
                if (File.Exists(p))
                    outList.Add(p);
                else if (Directory.Exists(p))
                    outList.AddRange(Directory.GetFiles(p, "*.md", SearchOption.AllDirectories).OrderBy(x => x, StringComparer.Ordinal));
                else
                    throw new FileNotFoundException("Markdown target not found: " + a);
            }
            return outList;
        }

        static string FindRepoRoot()
        {
            for (var dir = new DirectoryInfo(Directory.GetCurrentDirectory()); dir != null; dir = dir.Parent) {
                if (File.Exists(Path.Combine(dir.FullName, "geometry3Sharp_netstandard.csproj")))
                    return dir.FullName;
            }
            for (var dir = new DirectoryInfo(AppContext.BaseDirectory); dir != null; dir = dir.Parent) {
                if (File.Exists(Path.Combine(dir.FullName, "geometry3Sharp_netstandard.csproj")))
                    return dir.FullName;
            }
            throw new DirectoryNotFoundException("Repository root not found.");
        }
    }
}
