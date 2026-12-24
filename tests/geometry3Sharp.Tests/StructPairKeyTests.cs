using System.Collections.Generic;
using System.IO;
using System.Text.RegularExpressions;
using Xunit;

namespace g3.tests
{
    public class StructPairKeyTests
    {
        // The default hash of a KeyValuePair of structs reads its first field only: keys that share it collide, and a table of the edges at
        // one vertex or position is quadratic (#2230). A tuple hashes both.
        [Fact]
        public void NoHashTableOfTheLibraryIsKeyedByAKeyValuePair()
        {
            DirectoryInfo root = new DirectoryInfo(System.AppContext.BaseDirectory);
            while (root != null && !File.Exists(Path.Combine(root.FullName, "CLAUDE.md"))) root = root.Parent;
            Assert.NotNull(root);
            var key = new Regex(@"(?:Dictionary|HashSet)<\s*(?:System\.Collections\.Generic\.)?KeyValuePair<");
            var found = new List<string>();
            foreach (DirectoryInfo dir in root.GetDirectories()) {
                if (dir.Name.StartsWith(".") || dir.Name == "tests" || dir.Name == "benchmarks" || dir.Name == "tools" || dir.Name == "bin" || dir.Name == "obj")
                    continue;
                foreach (FileInfo file in dir.GetFiles("*.cs", SearchOption.AllDirectories))
                    if (key.IsMatch(File.ReadAllText(file.FullName)))
                        found.Add(file.Name);
            }
            Assert.Empty(found);
        }
    }
}
