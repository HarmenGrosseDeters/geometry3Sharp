// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Reflection;
using g3;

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
                if (args.Length > 1) {
                    Console.Error.WriteLine("--list takes no extra arguments.");
                    return 2;
                }
                foreach (IDocRenderScene s in scenes)
                    Console.WriteLine(s.Name);
                return 0;
            }

            if (args[0] == "--self-test") {
                if (args.Length != 1) {
                    Console.Error.WriteLine("--self-test takes no extra arguments; run subcommands separately.");
                    return 2;
                }
                return RunSelfTest();
            }

            if (args[0] == "--render") {
                if (args.Length > 2) {
                    Console.Error.WriteLine("Usage: DocRender --render <all|name>");
                    return 2;
                }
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
                if (args.Length < 2) {
                    Console.Error.WriteLine("--sync-snippets requires at least one Markdown file or directory.");
                    return 2;
                }
                List<string> files = ResolveMarkdownTargets(repoRoot, args.Skip(1).ToArray());
                int count = SnippetSync.Sync(examplesDir, files);
                Console.WriteLine($"sync complete ({count} file(s) updated).");
                return 0;
            }

            if (args[0] == "--check-snippets") {
                if (args.Length < 2) {
                    Console.Error.WriteLine("--check-snippets requires at least one Markdown file or directory.");
                    return 2;
                }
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

            Console.Error.WriteLine("Usage: DocRender --list | --self-test | --render <all|name> | --sync-snippets <md...> | --check-snippets <md...>");
            return 2;
        }

        static int RunSelfTest()
        {
            string tmp = Path.Combine(Path.GetTempPath(), "g3-docrender-selftest-" + Guid.NewGuid().ToString("N"));
            Directory.CreateDirectory(tmp);
            try {
                // 1. Verify SnippetSync detects fence aliases, drift, and duplicates
                string exDir = Path.Combine(tmp, "ex");
                Directory.CreateDirectory(exDir);
                File.WriteAllText(Path.Combine(exDir, "Demo.cs"),
                    "class Demo {\n    void F() {\n        // <snippet:a>\n        int x = 1;\n        // </snippet:a>\n    }\n}\n");
                string mdOk = Path.Combine(tmp, "ok.md");
                File.WriteAllText(mdOk, "<!-- snippet: Demo.cs#a -->\n```csharp\n```\n<!-- /snippet -->\n");
                SnippetSync.Sync(exDir, new[] { mdOk });
                if (SnippetSync.Check(exDir, new[] { mdOk }).Count != 0)
                    throw new InvalidOperationException("Synced snippet check failed.");

                string mdBypass = Path.Combine(tmp, "bypass.md");
                foreach (string badFence in new[] { "~~~cs\nint y = 2;\n~~~\n", "```c#\nint y = 2;\n```\n", "````csharp\nint y = 2;\n````\n" }) {
                    File.WriteAllText(mdBypass, badFence);
                    if (SnippetSync.Check(exDir, new[] { mdBypass }).Count == 0)
                        throw new InvalidOperationException("Bypass check failed on fence: " + badFence);
                }

                File.AppendAllText(Path.Combine(exDir, "Demo.cs"),
                    "// <snippet:a>\nint z = 3;\n// </snippet:a>\n");
                bool threwDup = false;
                try { SnippetSync.LoadSnippets(exDir); } catch (InvalidOperationException) { threwDup = true; }
                if (!threwDup)
                    throw new InvalidOperationException("Duplicate snippet key was not rejected.");

                // 2. Verify MeshPngRenderer produces deterministic valid PNG with non-zero mesh rasterization at 2^-12 scale and renders '|' glyph
                DMesh3 box = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(1, 1, 1)) }.Generate().MakeDMesh();
                MeshTransforms.Scale(box, 1.0 / 4096.0);
                var panel = new RenderPanel { Title = "Box", Subtitle = "a | b | scale 2^-12", Layers = { new MeshLayer(box, RgbColor.SlateBlue) } };
                var emptyPanel = new RenderPanel { Title = "Box", Subtitle = "a   b   scale 2^-12" };
                string p1 = Path.Combine(tmp, "a.png");
                string p2 = Path.Combine(tmp, "b.png");
                string pEmpty = Path.Combine(tmp, "empty.png");
                int painted1 = MeshPngRenderer.RenderCompositeCountingNonBackgroundPixels(360, 240, 1, new[] { panel }, "Test", p1);
                int painted2 = MeshPngRenderer.RenderCompositeCountingNonBackgroundPixels(360, 240, 1, new[] { panel }, "Test", p2);
                int paintedEmpty = MeshPngRenderer.RenderCompositeCountingNonBackgroundPixels(360, 240, 1, new[] { emptyPanel }, "Test", pEmpty);
                byte[] b1 = File.ReadAllBytes(p1);
                byte[] b2 = File.ReadAllBytes(p2);
                byte[] bEmpty = File.ReadAllBytes(pEmpty);
                if (b1.Length < 200 || b1[0] != 137 || b1[1] != 80 || b1[2] != 78 || b1[3] != 71)
                    throw new InvalidOperationException("Invalid PNG output.");
                if (!b1.AsSpan().SequenceEqual(b2) || painted1 != painted2)
                    throw new InvalidOperationException("PNG output was not deterministic.");
                if (painted1 <= paintedEmpty + 1000 || b1.AsSpan().SequenceEqual(bEmpty))
                    throw new InvalidOperationException("Mesh rasterization produced insufficient non-background pixels.");

                // 3. Verify '|' glyph renders visibly rather than falling back to space
                var pipePanel = new RenderPanel { Title = "Glyph", Subtitle = "a | b | c" };
                var spacePanel = new RenderPanel { Title = "Glyph", Subtitle = "a   b   c" };
                int paintedPipe = MeshPngRenderer.RenderCompositeCountingNonBackgroundPixels(360, 120, 1, new[] { pipePanel }, "Test", Path.Combine(tmp, "pipe.png"));
                int paintedSpace = MeshPngRenderer.RenderCompositeCountingNonBackgroundPixels(360, 120, 1, new[] { spacePanel }, "Test", Path.Combine(tmp, "space.png"));
                if (paintedPipe <= paintedSpace)
                    throw new InvalidOperationException("'|' glyph was not visibly rendered.");

                // 4. Verify PointLayer renders deterministic non-background pixels
                var cloudPts = new[] {
                    new Vector3d(0.0, 0.0, 0.0),
                    new Vector3d(1.0, 0.0, 0.0),
                    new Vector3d(0.0, 1.0, 0.0),
                    new Vector3d(1.0, 1.0, 1.0)
                };
                var ptPanel = new RenderPanel {
                    Title = "Points",
                    Subtitle = "4 pts",
                    Layers = { new PointLayer(cloudPts, RgbColor.Amber, radius: 4) }
                };
                var ptEmpty = new RenderPanel {
                    Title = "Points",
                    Subtitle = "4 pts"
                };
                string pt1 = Path.Combine(tmp, "pt1.png");
                string pt2 = Path.Combine(tmp, "pt2.png");
                string ptE = Path.Combine(tmp, "pte.png");
                int paintedPt1 = MeshPngRenderer.RenderCompositeCountingNonBackgroundPixels(240, 180, 1, new[] { ptPanel }, "Test", pt1);
                int paintedPt2 = MeshPngRenderer.RenderCompositeCountingNonBackgroundPixels(240, 180, 1, new[] { ptPanel }, "Test", pt2);
                int paintedPtEmpty = MeshPngRenderer.RenderCompositeCountingNonBackgroundPixels(240, 180, 1, new[] { ptEmpty }, "Test", ptE);
                if (paintedPt1 != paintedPt2 || !File.ReadAllBytes(pt1).AsSpan().SequenceEqual(File.ReadAllBytes(pt2)))
                    throw new InvalidOperationException("PointLayer PNG output was not deterministic.");
                if (paintedPt1 <= paintedPtEmpty + 40)
                    throw new InvalidOperationException("PointLayer rasterization produced insufficient non-background pixels.");

                Console.WriteLine("DocRender self-test OK.");
                return 0;
            } finally {
                if (Directory.Exists(tmp))
                    Directory.Delete(tmp, recursive: true);
            }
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
