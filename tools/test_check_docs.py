"""Unit tests of tools/check_docs.py (python3 -m unittest discover -s tools -p 'test_check_docs.py')."""

import io
import os
import sys
import tempfile
import unittest
from contextlib import redirect_stderr, redirect_stdout

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import check_docs as cd  # noqa: E402

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def write_file(base, rel, content):
    path = os.path.join(base, rel)
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w", encoding="utf-8") as fh:
        fh.write(content)


class CheckDocsUnitTests(unittest.TestCase):
    def test_detects_conflict_markers(self):
        for marker in ("<<<<<<< HEAD\n", ">>>>>>> origin/master\n", "||||||| base\n", "<<<<<<<\n"):
            with tempfile.TemporaryDirectory() as td:
                write_file(td, "README.md", "# Title\n" + marker)
                _, errors = cd.run_checks(td)
                self.assertTrue(any("conflict marker" in e for e in errors), (marker, errors))

    def test_detects_broken_relative_link_and_titled_link(self):
        with tempfile.TemporaryDirectory() as td:
            write_file(
                td,
                "README.md",
                '# Title\nSee [missing](docs/does-not-exist.md) and [titled](docs/nope.md "Title").\n',
            )
            _, errors = cd.run_checks(td)
            self.assertEqual(len([e for e in errors if "broken link" in e]), 2, errors)

    def test_accepts_titled_link_with_valid_anchor(self):
        with tempfile.TemporaryDirectory() as td:
            write_file(td, "README.md", '# Title\nSee [ok](docs/OPERATIONS.md#real-heading "Ops").\n')
            write_file(td, "docs/OPERATIONS.md", "# Operations\n## Real Heading ##\n")
            _, errors = cd.run_checks(td)
            self.assertEqual(errors, [])

    def test_rejects_absolute_and_escaping_paths(self):
        with tempfile.TemporaryDirectory() as td:
            write_file(td, "README.md", "# Title\n[abs](/tmp) and [esc](../../../../etc/hosts).\n")
            _, errors = cd.run_checks(td)
            self.assertTrue(any("absolute filesystem link" in e for e in errors), errors)
            self.assertTrue(any("escapes repository root" in e for e in errors), errors)

    def test_detects_broken_anchor_and_handles_duplicate_and_unicode_headings(self):
        with tempfile.TemporaryDirectory() as td:
            write_file(
                td,
                "README.md",
                "# Title\n"
                "[dup0](docs/OPERATIONS.md#section)\n"
                "[dup1](docs/OPERATIONS.md#section-1)\n"
                "[uni](docs/OPERATIONS.md#φ-bound)\n"
                "[bad](docs/OPERATIONS.md#section-2)\n",
            )
            write_file(td, "docs/OPERATIONS.md", "# Ops\n## Section\n## Section\n## Φ Bound\n")
            _, errors = cd.run_checks(td)
            self.assertEqual(len(errors), 1, errors)
            self.assertIn("broken anchor", errors[0])

    def test_accepts_valid_anchor_with_underscores_and_code(self):
        with tempfile.TemporaryDirectory() as td:
            write_file(td, "tools/README.md", "# Tools\n[g3cli](g3cli/README.md)\n")
            write_file(td, "tools/g3cli/README.md", "# g3cli\n[sub](docs/sub.md#cell_volumes--tpms)\n")
            write_file(td, "tools/g3cli/docs/sub.md", "# Sub\n## `cell_volumes` & `tpms`\n")
            _, errors = cd.run_checks(td)
            self.assertEqual(errors, [])

    def test_ignores_inline_code_and_indented_fenced_blocks(self):
        with tempfile.TemporaryDirectory() as td:
            write_file(
                td,
                "README.md",
                "# Title\n"
                "Inline `[fake](missing.md)` and `` ` ``` ` `` do not break parsing.\n"
                "  ```sh\n"
                "  # fake-heading\n"
                "  | " + ("x" * 520) + " |\n"
                "  [also-ignored](missing2.md)\n"
                "  ```\n"
                "Real [broken](still-missing.md).\n",
            )
            _, errors = cd.run_checks(td)
            self.assertEqual(len(errors), 1, errors)
            self.assertIn("still-missing.md", errors[0])

    def test_table_row_length_boundary(self):
        with tempfile.TemporaryDirectory() as td:
            row_500 = "| " + ("a" * 496) + " |"
            row_501 = "| " + ("a" * 497) + " |"
            self.assertEqual(len(row_500), 500)
            self.assertEqual(len(row_501), 501)
            write_file(td, "docs/guides/sample.md", f"# Sample\n\n| A |\n|---|\n{row_500}\n")
            write_file(td, "docs/OPERATIONS.md", "# Ops\n[sample](guides/sample.md)\n")
            _, errors = cd.run_checks(td)
            self.assertEqual(errors, [])

            write_file(td, "docs/guides/sample.md", f"# Sample\n\n| A |\n|---|\n{row_501}\n")
            _, errors = cd.run_checks(td)
            self.assertTrue(any("table row is 501 chars" in e for e in errors), errors)

    def test_index_completeness_fails_closed_when_index_missing(self):
        with tempfile.TemporaryDirectory() as td:
            write_file(td, "docs/internal/qa/orphan.md", "# Orphan\n")
            _, errors = cd.run_checks(td)
            self.assertTrue(any("docs/internal/qa/README.md: missing index file" in e for e in errors), errors)

    def test_index_completeness_uses_boundary_match_and_archive_walk(self):
        with tempfile.TemporaryDirectory() as td:
            write_file(td, "docs/internal/qa/README.md", "# QA\n- [foo](foo-bar.md)\n")
            write_file(td, "docs/internal/qa/foo-bar.md", "# Foo Bar\n")
            write_file(td, "docs/internal/qa/bar.md", "# Bar\n")
            write_file(td, "docs/internal/archive/README.md", "# Archive\n")
            write_file(td, "docs/internal/archive/top.md", "# Top\n")
            write_file(td, "docs/internal/archive/sub/deep.md", "# Deep\n")
            _, errors = cd.run_checks(td)
            self.assertTrue(any("missing index entry for 'bar.md'" in e for e in errors), errors)
            self.assertTrue(any("missing index entry for 'top.md'" in e for e in errors), errors)
            self.assertTrue(any("missing index entry for 'sub/deep.md'" in e for e in errors), errors)

    def test_docs_root_allowlist_and_skip_dirs(self):
        with tempfile.TemporaryDirectory() as td:
            write_file(td, "docs/README.md", "# Hub\n")
            write_file(td, "docs/RANDOM_NEW_DOC.md", "# Random\n")
            write_file(td, "test-results/ignored.md", "[bad](missing.md)\n")
            _, errors = cd.run_checks(td)
            self.assertEqual(len(errors), 1, errors)
            self.assertIn("unexpected file in docs/ root", errors[0])

    def test_main_exit_codes(self):
        with tempfile.TemporaryDirectory() as td:
            write_file(td, "README.md", "# Clean\n")
            buf_out, buf_err = io.StringIO(), io.StringIO()
            with redirect_stdout(buf_out), redirect_stderr(buf_err):
                self.assertEqual(cd.main(["--root", td]), 0)
            self.assertIn("OK", buf_out.getvalue())

            write_file(td, "README.md", "# Broken\n[x](nope.md)\n")
            buf_out, buf_err = io.StringIO(), io.StringIO()
            with redirect_stdout(buf_out), redirect_stderr(buf_err):
                self.assertEqual(cd.main(["--root", td]), 1)
            self.assertIn("broken link", buf_err.getvalue())

    def test_paragraph_length_boundary_and_wrapping(self):
        with tempfile.TemporaryDirectory() as td:
            p700 = "a" * 700
            p701 = "a" * 701
            write_file(td, "docs/guides/sample.md", f"# Sample\n\n{p700}\n")
            write_file(td, "docs/OPERATIONS.md", "# Ops\n[sample](guides/sample.md)\n")
            _, errors = cd.run_checks(td, paragraph_baseline={})
            self.assertEqual(errors, [])

            write_file(td, "docs/guides/sample.md", f"# Sample\n\n{p701}\n")
            _, errors = cd.run_checks(td, paragraph_baseline={})
            self.assertEqual(len(errors), 1, errors)
            self.assertIn("1 paragraph(s) over 700 chars (baseline 0)", errors[0])
            self.assertIn("L3 (701c)", errors[0])

            # Hard-wrapping a >700-char paragraph across multiple lines still triggers the cap.
            wrapped = "\n".join(["b" * 70 for _ in range(10)]) + "\nc"  # 10*70 + 9 spaces + 1 + 1 = 711 chars
            write_file(td, "docs/guides/sample.md", f"# Sample\n\n{wrapped}\n")
            _, errors = cd.run_checks(td, paragraph_baseline={})
            self.assertEqual(len(errors), 1, errors)
            self.assertIn("L3 (711c)", errors[0])

    def test_paragraph_boundaries_for_lists_blockquotes_and_fences(self):
        with tempfile.TemporaryDirectory() as td:
            # Separate list items and blank-separated blockquotes do not merge into one paragraph.
            bullet = "- " + ("x" * 400)
            quote = "> " + ("q" * 400)
            fence = "```csharp\n" + ("// " + "z" * 800) + "\n```"
            md = (
                "# Sample\n\n"
                f"{bullet}\n"
                f"{bullet}\n"
                f"  {bullet}\n\n"
                f"{quote}\n"
                ">\n"
                f"{quote}\n\n"
                f"{fence}\n"
            )
            write_file(td, "docs/guides/sample.md", md)
            write_file(td, "docs/OPERATIONS.md", "# Ops\n[sample](guides/sample.md)\n")
            _, errors = cd.run_checks(td, paragraph_baseline={})
            self.assertEqual(errors, [])

            # A single wrapped blockquote exceeding 700 chars fails.
            long_quote = "> " + ("q" * 360) + "\n> " + ("q" * 360)
            write_file(td, "docs/guides/sample.md", f"# Sample\n\n{long_quote}\n")
            _, errors = cd.run_checks(td, paragraph_baseline={})
            self.assertEqual(len(errors), 1, errors)
            self.assertIn("L3 (721c)", errors[0])

    def test_paragraph_ratchet_baseline_allows_at_or_below_and_fails_above(self):
        with tempfile.TemporaryDirectory() as td:
            long_p = "w" * 720
            write_file(td, "docs/OPERATIONS.md", "# Ops\n[sample](guides/sample.md)\n")
            write_file(td, "docs/guides/sample.md", f"# Sample\n\n{long_p}\n\n{long_p}\n")

            # Equal to baseline passes; strictly below baseline also passes (shrinking).
            _, errors_eq = cd.run_checks(td, paragraph_baseline={"docs/guides/sample.md": 2})
            self.assertEqual(errors_eq, [])
            _, errors_below = cd.run_checks(td, paragraph_baseline={"docs/guides/sample.md": 3})
            self.assertEqual(errors_below, [])

            # Adding a paragraph above baseline fails.
            _, errors_over = cd.run_checks(td, paragraph_baseline={"docs/guides/sample.md": 1})
            self.assertEqual(len(errors_over), 1, errors_over)
            self.assertIn("2 paragraph(s) over 700 chars (baseline 1)", errors_over[0])

    def test_paragraph_edge_cases_headings_quotes_fences_crlf_and_truncation(self):
        with tempfile.TemporaryDirectory() as td:
            write_file(td, "docs/OPERATIONS.md", "# Ops\n[sample](guides/sample.md)\n")

            # Empty and whitespace-only files pass cleanly.
            write_file(td, "docs/guides/sample.md", "\r\n   \r\n")
            _, errors = cd.run_checks(td, paragraph_baseline={})
            self.assertEqual(errors, [])

            # Non-heading lines starting with '#' (e.g. PR ref #1431) are NOT dropped.
            write_file(td, "docs/guides/sample.md", "# Sample\n\n" + ("a" * 400) + "\n#1431 " + ("b" * 400) + "\n")
            _, errors = cd.run_checks(td, paragraph_baseline={})
            self.assertEqual(len(errors), 1, errors)
            self.assertIn("L3 (807c)", errors[0])

            # Nested blockquote blank lines, headings, HRs, tables, and fenced blocks inside quotes do not merge.
            md_quotes = (
                "# Sample\r\n\r\n"
                "> > " + ("a" * 400) + "\r\n> >\r\n> > " + ("b" * 400) + "\r\n\r\n"
                "> ### Note heading\r\n> " + ("c" * 695) + "\r\n\r\n"
                "> " + ("d" * 400) + "\r\n> ---\r\n> " + ("e" * 400) + "\r\n\r\n"
                "> | A | B |\r\n> |---|---|\r\n> | " + ("f" * 350) + " | " + ("g" * 350) + " |\r\n\r\n"
                "> ```csharp\r\n> // " + ("z" * 750) + "\r\n> ```\r\n\r\n"
                "- - -\r\n" + ("h" * 696) + "\r\n"
            )
            write_file(td, "docs/guides/sample.md", md_quotes)
            _, errors = cd.run_checks(td, paragraph_baseline={})
            self.assertEqual(errors, [])

            # A fenced block directly abutting prose with no blank lines splits the paragraphs.
            md_abut = ("p" * 400) + "\n```text\ncode\n```\n" + ("q" * 400) + "\n"
            write_file(td, "docs/guides/sample.md", md_abut)
            _, errors = cd.run_checks(td, paragraph_baseline={})
            self.assertEqual(errors, [])

            # Inline triple-backtick code span at line start does not open a fence and swallow prose.
            md_inline = "```foo``` " + ("k" * 700) + "\n"
            write_file(td, "docs/guides/sample.md", md_inline)
            _, errors = cd.run_checks(td, paragraph_baseline={})
            self.assertEqual(len(errors), 1, errors)
            self.assertIn("L1 (710c)", errors[0])

            # More than 5 violations report the first 5 plus the truncated remainder count.
            seven_long = "\n\n".join("m" * 710 for _ in range(7)) + "\n"
            write_file(td, "docs/guides/sample.md", seven_long)
            _, errors = cd.run_checks(td, paragraph_baseline={})
            self.assertEqual(len(errors), 1, errors)
            self.assertIn("7 paragraph(s) over 700 chars (baseline 0)", errors[0])
            self.assertIn("(+2 more)", errors[0])

    def test_print_paragraph_baseline_cli_and_repo_baseline_validity(self):
        buf_out, buf_err = io.StringIO(), io.StringIO()
        with redirect_stdout(buf_out), redirect_stderr(buf_err):
            rc = cd.main(["--root", ROOT, "--print-paragraph-baseline"])
        self.assertEqual(rc, 0)
        self.assertEqual(buf_err.getvalue(), "")

        actual = cd.measure_long_paragraphs(ROOT)
        expected_lines = ["PARAGRAPH_LENGTH_BASELINE = {"]
        for rel in sorted(actual):
            expected_lines.append(f'    "{rel}": {len(actual[rel])},')
        expected_lines.append("}")
        self.assertEqual(buf_out.getvalue().strip(), "\n".join(expected_lines))

        user_facing = set(cd._user_facing_files(ROOT))
        for rel, cap in cd.PARAGRAPH_LENGTH_BASELINE.items():
            self.assertIn(rel, user_facing, f"baseline file is not user-facing: {rel}")
            self.assertTrue(os.path.isfile(os.path.join(ROOT, rel)), f"baseline file missing: {rel}")
            self.assertGreater(cap, 0, f"zero baseline entry should be removed: {rel}")
            self.assertLessEqual(len(actual.get(rel, [])), cap, f"{rel} exceeds baseline")

    def test_named_code_check(self):
        with tempfile.TemporaryDirectory() as d:
            os.makedirs(os.path.join(d, "mesh_ops"))
            with open(os.path.join(d, "mesh_ops", "A.cs"), "w") as fh:
                fh.write("partial class Alpha { void beta() {} }\n")
            with open(os.path.join(d, "mesh_ops", "B.cs"), "w") as fh:
                fh.write("class Other { void gamma() {} }\n")
            md = os.path.join(d, "x.md")
            with open(md, "w") as fh:
                fh.write("**Names**: `Alpha.beta`, `gamma`, `Alpha.gamma`, `Missing.beta`, `nothere`.\n")
            errors = cd.check_named_code(d, ["x.md"])
            joined = "\n".join(errors)
            self.assertEqual(len(errors), 3, joined)
            self.assertIn("`Alpha.gamma`", joined)
            self.assertIn("`Missing.beta`", joined)
            self.assertIn("`nothere`", joined)

    def test_named_code_check_uses_whole_words_and_is_wired_into_run_checks(self):
        with tempfile.TemporaryDirectory() as d:
            os.makedirs(os.path.join(d, "mesh_ops"))
            with open(os.path.join(d, "mesh_ops", "A.cs"), "w") as fh:
                fh.write("partial class Alpha { void beta() {} }\n")
            with open(os.path.join(d, "x.md"), "w") as fh:
                fh.write("**Names**: `Alpha.bet`, `bet`.\n")
            errors = cd.check_named_code(d, ["x.md"])
            self.assertEqual(len(errors), 2, errors)
            md_files, run_errors = cd.run_checks(d)
            self.assertTrue(any("named code" in e for e in run_errors), run_errors)

    def test_repo_passes_all_checks(self):
        md_files, errors = cd.run_checks(ROOT)
        self.assertGreater(len(md_files), 100)
        self.assertEqual(errors, [])


if __name__ == "__main__":
    unittest.main()
