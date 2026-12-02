"""Unit tests of tools/check_ratchets.py, on small C# texts, and the repository against its budget.

    python -m unittest discover -s tools -p "test_*.py"
"""

import copy
import os
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import check_ratchets as R  # noqa: E402

SAMPLE = '''
namespace KRPC.Bridge.Sample
{
    /// <summary>The service.</summary>
    [KRPCService (Name = "Sample", GameScene = GameScene.Flight)]
    public static class SampleService
    {
        static readonly Func<int> lambda = () => { return 1; };
        static readonly string text = "a { brace } in a string";

        /// <summary>Documented.</summary>
        [KRPCProcedure]
        public static IList<double> Good (string a = "x{")
        {
            var s = $"{(a == "}" ? "{" : "y")} and {{literal}}";
            var v = @"verbatim ""}"" {";
            char c = '{';
            // a comment {
            /* another } */
            int Local (int x) { return x; }
            return new List<double> { Local (1) };
        }

        [KRPCProcedure]
        public static IList<double> NoDoc ()
        {
            var l = new List<double> ();
            return l.ToArray ();
        }

        /// <summary>Declared array.</summary>
        [KRPCProcedure]
        public static double[] Declared ()
        {
            return new double [0];
        }

        /// <summary>Bytes are kRPC's scalar.</summary>
        [KRPCProcedure]
        public static byte[] Bytes ()
        {
            return new byte [0];
        }

        /// <summary>A property.</summary>
        [KRPCProperty]
        public static bool Flag {
            get { return true; }
        }

        public SampleService (int x)
        {
        }

        static void Layouts ()
        {
            var l = L ("sample_v1", 1, 1, "frame");
            var m = LayoutRegistry.Declare (SampleFormat.OtherLayout, "S", "S", 1, 1, "text");
        }
    }

    static class SampleFormat
    {
        internal const string OtherLayout = "sample_other_v1";
    }
}
'''


class LexerTests(unittest.TestCase):

    def test_blank_code_keeps_lines_and_drops_literal_braces(self):
        code = R.blank_code(SAMPLE)
        self.assertEqual(code.count("\n"), SAMPLE.count("\n"))
        self.assertEqual(len(code), len(SAMPLE))
        self.assertEqual(code.count("{"), code.count("}"))
        self.assertNotIn("brace", code)
        self.assertNotIn("comment", code)

    def test_methods_constructors_and_accessors_are_found_lambdas_are_not(self):
        names = {q: (a, b) for (q, a, b, _h, _e) in R.methods(SAMPLE)}
        for expected in ("SampleService.Good", "SampleService.NoDoc", "SampleService.Declared",
                         "SampleService.Flag.get", "SampleService.SampleService", "SampleService.Layouts"):
            self.assertIn(expected, names)
        self.assertNotIn("SampleService.Local", names)       # inside Good
        self.assertFalse(any("lambda" in q for q in names))
        a, b = names["SampleService.Good"]
        lines = SAMPLE.splitlines()
        self.assertIn("public static IList<double> Good", lines[a - 1])
        self.assertEqual(lines[b - 1].strip(), "}")
        self.assertEqual(b - a + 1, 10)


class MemberTests(unittest.TestCase):

    def setUp(self):
        self.sources = {os.path.join(R.ROOT, "src", "Sample.cs"): SAMPLE}
        self.members = R.krpc_members(self.sources)

    def test_members_and_documentation(self):
        self.assertEqual(sorted(m[1] for m in self.members), ["Bytes", "Declared", "Flag", "Good", "NoDoc"])
        self.assertEqual(R.undocumented(self.members), ["Sample.NoDoc"])

    def test_array_returns(self):
        self.assertEqual(R.array_returns(self.members, self.sources), ["Sample.Declared", "Sample.NoDoc"])

    def test_layouts_literal_and_constant(self):
        names, unresolved = R.declared_layouts(self.sources)
        self.assertEqual(sorted(names), ["sample_other_v1", "sample_v1"])
        self.assertEqual(unresolved, set())


class RatchetTests(unittest.TestCase):

    def measure(self):
        return {"files": {"a.cs": 1600, "b.cs": 100}, "methods": {"a.cs::A.M": 250, "a.cs::A.N": 10},
                "undocumented_krpc": ["S.X"], "array_returns": [], "layouts_outside_golden": ["t_v1"],
                "unresolved_layouts": []}

    def budget(self):
        return {"file_lines_ceiling": 1500, "method_lines_ceiling": 200, "files": {"a.cs": 1600},
                "methods": {"a.cs::A.M": 250}, "undocumented_krpc": ["S.X"], "array_returns": [],
                "layouts_outside_golden": ["t_v1"]}

    def test_holds_at_the_measure(self):
        self.assertEqual(R.check(self.measure(), self.budget()), [])

    def test_growth_is_refused(self):
        m = self.measure()
        m["files"]["a.cs"] = 1601
        m["methods"]["a.cs::A.N"] = 201          # a method crossing the common ceiling
        m["files"]["c.cs"] = 1501                # a new file over the ceiling
        problems = R.check(m, self.budget())
        self.assertEqual(len(problems), 3, problems)

    def test_ratchet_is_tight(self):
        m = self.measure()
        m["files"]["a.cs"] = 1550
        problems = R.check(m, self.budget())
        self.assertEqual(len(problems), 1)
        self.assertIn("LOWER the ceiling to 1550", problems[0])
        m["files"]["a.cs"] = 1400
        self.assertIn("remove its line", R.check(m, self.budget())[0])

    def test_named_exceptions_only_shrink(self):
        m = self.measure()
        m["undocumented_krpc"] = ["S.X", "S.Y"]
        self.assertIn("new, refused", R.check(m, self.budget())[0])
        m["undocumented_krpc"] = []
        self.assertIn("remove it", R.check(m, self.budget())[0])

    def test_write_lowers_and_never_raises(self):
        m = self.measure()
        m["files"]["a.cs"] = 1550
        m["undocumented_krpc"] = []
        new, refused = R.lowered(m, self.budget())
        self.assertEqual(refused, [])
        self.assertEqual(new["files"], {"a.cs": 1550})
        self.assertEqual(new["undocumented_krpc"], [])
        self.assertEqual(R.check(m, new), [])
        m["files"]["a.cs"] = 1700
        new, refused = R.lowered(m, self.budget())
        self.assertIsNone(new)
        self.assertTrue(refused)


class RepositoryTests(unittest.TestCase):

    def test_the_repository_holds_its_budget(self):
        budget = R.load_budget()
        m = R.measure()
        self.assertEqual(R.check(m, copy.deepcopy(budget)), [])
        self.assertEqual(budget["array_returns"], [])
        self.assertEqual(budget["undocumented_krpc"], [])


if __name__ == "__main__":
    unittest.main()
