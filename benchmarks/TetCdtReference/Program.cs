using System;

namespace TetCdtReference
{
    static class Program
    {
        static int Main(string[] args)
        {
            if (args.Length > 0 && args[0] == "selftest") return SelfTest.Run();
            Console.Error.WriteLine("usage: TetCdtReference selftest   (milestone 1: segment recovery on constructed inputs; docs/design/TET_CDT_DESIGN.md section 9)");
            return 2;
        }
    }
}
