using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using System.Threading;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR11
{
    // Promise: the name, "SnapToIncrement" (the nearest multiple of the increment; the code rounds up only if the remainder is above half).
    // Input: 1.0 with increment 0.1. Exact: 1.0 = 10 * 0.1 is on the grid, so 1.0 (|error| of any nearest multiple <= 0.05).
    // Code: (long)(1.0 / 0.1) = 10, but 1.0 % 0.1 = 0.09999999999999995 > 0.05, so 11 increments: 1.1.
    // Not rounding: 1.0 plus or minus one ulp gives 1.0.
    public class HelpA_01_SnapToIncrementOneTooHigh
    {
        [Theory]
        [InlineData(1.0, 0.1)]      // code: 1.1
        [InlineData(0.5, 0.1)]      // code: 0.6
        [InlineData(-1.0, 0.1)]     // code: -1.1
        [InlineData(0.25, 0.05)]    // code: 0.3
        [InlineData(3.0, 0.2)]      // code: 3.2
        public void MultipleOfTheIncrementStays(double value, double increment)
        {
            double actual = Snapping.SnapToIncrement(value, increment);
            Assert.True(Math.Abs(actual - value) < 1e-9,
                "SnapToIncrement(" + value.ToString("R", CultureInfo.InvariantCulture) + ", " + increment.ToString("R", CultureInfo.InvariantCulture)
                + "): expected " + value.ToString("R", CultureInfo.InvariantCulture) + ", actual " + actual.ToString("R", CultureInfo.InvariantCulture));
        }
    }

    // Promise: the declaration "HashBuilder(int init = unchecked((int)2166136261))" and "Construct hash of multiple values using FNV hash"
    // (FNV starts at the offset basis 2166136261, so that leading zeros change the hash).
    // Input: new HashBuilder(). Exact: 2166136261 - 2^32 = -2128831035.
    // Code: 0 (the struct's implicit parameterless constructor is chosen), and Add(0) gives 0 * 16777619 ^ 0 = 0 however often it is called.
    public class HelpA_02_HashBuilderStartsAtZero
    {
        [Fact]
        public void DefaultStartIsTheOffsetBasis()
        {
            HashBuilder h = new HashBuilder();
            int expected = unchecked((int)2166136261);
            Assert.True(h.Hash == expected, "new HashBuilder().Hash: expected " + expected + ", actual " + h.Hash);
        }

        // With the declared start: (0) is B * P, (0, 0) is B * P * P (mod 2^32). B and P are odd and P != 1, so the two differ.
        [Fact]
        public void LeadingZerosChangeTheHash()
        {
            HashBuilder one = new HashBuilder();
            one.Add(0);
            HashBuilder two = new HashBuilder();
            two.Add(0); two.Add(0);
            Assert.True(one.Hash != two.Hash, "hash of (0) and of (0, 0): expected two different values, actual " + one.Hash + " and " + two.Hash);
        }
    }

    // Promise: "utility class for parsing command-line arguments", "-samples 7"; the library reads and writes numbers in invariant culture elsewhere.
    // Input: "-scale 0.5" while the current culture has a decimal comma and a group point (as de-DE). Exact: 0.5.
    // Code: float.TryParse(value, out fValue) takes the point as group separator: 5, and Parse returns true.
    // (The culture is built from the invariant one, so the test also works in globalization-invariant mode.)
    public class HelpA_03_CommandArgumentFloatCulture
    {
        [Fact]
        public void DecimalPointIsReadInEveryCulture()
        {
            CultureInfo before = Thread.CurrentThread.CurrentCulture;
            CultureInfo comma = (CultureInfo)CultureInfo.InvariantCulture.Clone();
            comma.NumberFormat.NumberDecimalSeparator = ",";
            comma.NumberFormat.NumberGroupSeparator = ".";
            bool ok;
            float actual;
            try {
                Thread.CurrentThread.CurrentCulture = comma;
                CommandArgumentSet args = new CommandArgumentSet();
                args.Register("-scale", 1.0f);
                ok = args.Parse(new string[] { "-scale", "0.5" });
                actual = args.Floats["-scale"];
            } finally {
                Thread.CurrentThread.CurrentCulture = before;
            }
            Assert.True(ok && actual == 0.5f, "-scale 0.5: expected true and 0.5, actual " + ok + " and " + actual.ToString("R", CultureInfo.InvariantCulture));
        }
    }

    // Promise: hue is an angle in degrees (period 360), and ConvertToRGB wraps h > 360 and h < 0 itself.
    // Input: s = v = 1 and h = 780 = 60 + 2 * 360. Exact: hue 60 is yellow (1, 1, 0). Code: 780 - 360 = 420, clamped to 360: red (1, 0, 0).
    // Input: h = 6 * 137.5 = 825 = 105 + 2 * 360 (seventh colour of a golden-angle palette). Exact: hue 105, sector 1,
    // x = 1 - |1.75 % 2 - 1| = 0.25: (0.25, 1, 0). Code: red (1, 0, 0).
    // Input: h = -420 = 300 - 2 * 360. Exact: hue 300 is magenta (1, 0, 1). Code: -60, clamped to 0: red (1, 0, 0).
    public class HelpA_04_HueWrapsOnlyOnce
    {
        [Theory]
        [InlineData(780f, 1f, 1f, 0f)]
        [InlineData(825f, 0.25f, 1f, 0f)]
        [InlineData(-420f, 1f, 0f, 1f)]
        public void HueHasPeriod360(float hue, float r, float g, float b)
        {
            Colorf c = new ColorHSV(hue, 1f, 1f).ConvertToRGB();
            bool same = Math.Abs(c.r - r) < 1e-4f && Math.Abs(c.g - g) < 1e-4f && Math.Abs(c.b - b) < 1e-4f;
            Assert.True(same, "hue " + hue + ": expected (" + r + ", " + g + ", " + b + "), actual (" + c.r + ", " + c.g + ", " + c.b + ")");
        }
    }

    // Promise: the names, "IsValidFilenameCharacter" and "IsValidFilenameString".
    // Input: '/' and "part/1.stl". Exact: false, '/' separates folders and can't be in a file name on any platform
    // (it is in Path.GetInvalidFileNameChars() on Windows and on Unix).
    // Code: tests Path.GetInvalidPathChars(), which holds no '/', so true for both.
    public class HelpA_05_SlashInFilename
    {
        [Fact]
        public void SlashIsNotAFilenameCharacter()
        {
            bool actual = FileSystemUtils.IsValidFilenameCharacter('/');
            Assert.True(actual == false, "IsValidFilenameCharacter('/'): expected False, actual " + actual);
        }

        [Fact]
        public void StringWithSlashIsNotAFilename()
        {
            bool actual = FileSystemUtils.IsValidFilenameString("part/1.stl");
            Assert.True(actual == false, "IsValidFilenameString(\"part/1.stl\"): expected False, actual " + actual);
        }
    }

    // OPEN CONTRACT (no text settles it, but it surprises nearly every caller).
    // Nearest promise: the sibling Colorf(int r, int g, int b, int a = 255) takes int arguments as "byte values 0..255"; Colorb holds bytes.
    // Input: int variables 10, 20, 30. Expected: (10, 20, 30, 255).
    // Code: int variables do not convert to byte implicitly, but they do to float, so the [0,1] float constructor runs and saturates: (255, 255, 255, 255).
    // (Constants, new Colorb(10, 20, 30), do pick the byte constructor.)
    public class HelpA_06_ColorbFromIntVariables
    {
        [Fact]
        public void IntVariablesAreByteValues()
        {
            int r = 10, g = 20, b = 30;
            Colorb c = new Colorb(r, g, b);
            Assert.True(c.r == 10 && c.g == 20 && c.b == 30 && c.a == 255,
                "new Colorb(10, 20, 30) from int variables: expected (10, 20, 30, 255), actual (" + c.r + ", " + c.g + ", " + c.b + ", " + c.a + ")");
        }
    }
}
