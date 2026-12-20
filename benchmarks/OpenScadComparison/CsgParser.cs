// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Globalization;
using System.Text;

namespace OpenScadComparison
{
    /// <summary>
    /// Clean-room recursive-descent parser for documented OpenSCAD .csg tree output.
    /// Does not execute arbitrary script code; preserves unknown/unsupported nodes verbatim
    /// so callers can count and report them without silently dropping geometry.
    /// </summary>
    public sealed class CsgParser
    {
        public const int MaxDepth = 512;
        public const int MaxTokens = 2_000_000;

        readonly string text;
        int pos;
        int line = 1;
        int tokenCount;

        public CsgParser(string text)
        {
            this.text = text ?? throw new ArgumentNullException(nameof(text));
        }

        public static List<CsgNode> ParseAll(string text)
        {
            var parser = new CsgParser(text);
            return parser.ParseStatements(stopAtBrace: false, depth: 0);
        }

        List<CsgNode> ParseStatements(bool stopAtBrace, int depth)
        {
            if (depth > MaxDepth)
                throw new FormatException($"CSG nesting exceeds maximum depth {MaxDepth} at line {line}");
            var nodes = new List<CsgNode>();
            while (true) {
                SkipWhitespaceAndComments();
                if (pos >= text.Length) {
                    if (stopAtBrace)
                        throw new FormatException($"Unexpected EOF waiting for '}}' at line {line}");
                    break;
                }
                char ch = text[pos];
                if (ch == '}') {
                    if (!stopAtBrace)
                        throw new FormatException($"Unexpected '}}' at line {line}");
                    pos++;
                    BumpToken();
                    break;
                }
                if (ch == ';') {
                    pos++;
                    BumpToken();
                    continue;
                }
                nodes.Add(ParseNode(depth));
            }
            return nodes;
        }

        CsgNode ParseNode(int depth)
        {
            if (depth > MaxDepth)
                throw new FormatException($"CSG nesting exceeds maximum depth {MaxDepth} at line {line}");
            SkipWhitespaceAndComments();
            int startLine = line;
            CsgModifier mod = CsgModifier.None;
            if (pos < text.Length) {
                char c = text[pos];
                if (c == '#') { mod = CsgModifier.Debug; pos++; BumpToken(); }
                else if (c == '%') { mod = CsgModifier.Background; pos++; BumpToken(); }
                else if (c == '*') { mod = CsgModifier.Disable; pos++; BumpToken(); }
                else if (c == '!') { mod = CsgModifier.Root; pos++; BumpToken(); }
            }
            SkipWhitespaceAndComments();
            string name = ParseIdentifier();
            SkipWhitespaceAndComments();
            Expect('(');
            var args = ParseArgumentList(depth + 1);
            SkipWhitespaceAndComments();

            var node = new CsgNode {
                Name = name,
                Modifier = mod,
                Arguments = args,
                Line = startLine
            };

            if (pos < text.Length && text[pos] == '{') {
                pos++;
                BumpToken();
                node.IsBlock = true;
                node.Children = ParseStatements(stopAtBrace: true, depth: depth + 1);
            } else if (pos < text.Length && text[pos] == ';') {
                pos++;
                BumpToken();
                node.IsBlock = false;
            } else {
                throw new FormatException($"Expected '{{' or ';' after '{name}(...)' at line {line}");
            }
            return node;
        }

        List<CsgArgument> ParseArgumentList(int depth)
        {
            var args = new List<CsgArgument>();
            while (true) {
                SkipWhitespaceAndComments();
                if (pos >= text.Length)
                    throw new FormatException($"Unexpected EOF in argument list at line {line}");
                if (text[pos] == ')') {
                    pos++;
                    BumpToken();
                    break;
                }
                string argName = null;
                CsgValue val;
                if (IsIdentStart(text[pos])) {
                    int savedPos = pos;
                    int savedLine = line;
                    string ident = ParseIdentifier();
                    SkipWhitespaceAndComments();
                    if (pos < text.Length && text[pos] == '=') {
                        pos++;
                        BumpToken();
                        argName = ident;
                        val = ParseValue(depth);
                    } else {
                        pos = savedPos;
                        line = savedLine;
                        val = ParseValue(depth);
                    }
                } else {
                    val = ParseValue(depth);
                }
                args.Add(new CsgArgument { Name = argName, Value = val });
                SkipWhitespaceAndComments();
                if (pos < text.Length && text[pos] == ',') {
                    pos++;
                    BumpToken();
                } else if (pos < text.Length && text[pos] == ')') {
                    pos++;
                    BumpToken();
                    break;
                } else {
                    throw new FormatException($"Expected ',' or ')' in argument list at line {line}");
                }
            }
            return args;
        }

        CsgValue ParseValue(int depth)
        {
            if (depth > MaxDepth)
                throw new FormatException($"CSG value nesting exceeds maximum depth {MaxDepth} at line {line}");
            SkipWhitespaceAndComments();
            if (pos >= text.Length)
                throw new FormatException($"Unexpected EOF parsing value at line {line}");
            char ch = text[pos];
            if (ch == '"')
                return CsgValue.FromString(ParseString());
            if (ch == '[')
                return CsgValue.FromArray(ParseArray(depth + 1));
            if (ch == '-' || ch == '+' || char.IsDigit(ch) || ch == '.')
                return CsgValue.FromNumber(ParseNumber());
            if (IsIdentStart(ch)) {
                string ident = ParseIdentifier();
                if (ident == "true") return CsgValue.FromBool(true);
                if (ident == "false") return CsgValue.FromBool(false);
                if (ident == "undef") return CsgValue.Undef;
                if (ident == "inf") return CsgValue.FromNumber(double.PositiveInfinity);
                if (ident == "nan") return CsgValue.FromNumber(double.NaN);
                return CsgValue.FromString(ident);
            }
            throw new FormatException($"Unexpected character '{ch}' parsing value at line {line}");
        }

        List<CsgValue> ParseArray(int depth)
        {
            Expect('[');
            var items = new List<CsgValue>();
            while (true) {
                SkipWhitespaceAndComments();
                if (pos >= text.Length)
                    throw new FormatException($"Unexpected EOF in array at line {line}");
                if (text[pos] == ']') {
                    pos++;
                    BumpToken();
                    break;
                }
                items.Add(ParseValue(depth));
                SkipWhitespaceAndComments();
                if (pos < text.Length && text[pos] == ',') {
                    pos++;
                    BumpToken();
                } else if (pos < text.Length && text[pos] == ']') {
                    pos++;
                    BumpToken();
                    break;
                } else {
                    throw new FormatException($"Expected ',' or ']' in array at line {line}");
                }
            }
            return items;
        }

        string ParseString()
        {
            Expect('"');
            var sb = new StringBuilder();
            while (pos < text.Length) {
                char c = text[pos++];
                if (c == '"') {
                    BumpToken();
                    return sb.ToString();
                }
                if (c == '\\') {
                    if (pos >= text.Length)
                        throw new FormatException($"Unterminated escape sequence at line {line}");
                    char esc = text[pos++];
                    switch (esc) {
                        case '"': sb.Append('"'); break;
                        case '\\': sb.Append('\\'); break;
                        case 'n': sb.Append('\n'); break;
                        case 'r': sb.Append('\r'); break;
                        case 't': sb.Append('\t'); break;
                        default: sb.Append(esc); break;
                    }
                } else {
                    if (c == '\n') line++;
                    sb.Append(c);
                }
            }
            throw new FormatException($"Unterminated string literal at line {line}");
        }

        double ParseNumber()
        {
            int start = pos;
            if (pos < text.Length && (text[pos] == '-' || text[pos] == '+'))
                pos++;
            bool sawDigit = false;
            while (pos < text.Length && char.IsDigit(text[pos])) { pos++; sawDigit = true; }
            if (pos < text.Length && text[pos] == '.') {
                pos++;
                while (pos < text.Length && char.IsDigit(text[pos])) { pos++; sawDigit = true; }
            }
            if (!sawDigit)
                throw new FormatException($"Malformed number at line {line}");
            if (pos < text.Length && (text[pos] == 'e' || text[pos] == 'E')) {
                pos++;
                if (pos < text.Length && (text[pos] == '-' || text[pos] == '+'))
                    pos++;
                bool sawExp = false;
                while (pos < text.Length && char.IsDigit(text[pos])) { pos++; sawExp = true; }
                if (!sawExp)
                    throw new FormatException($"Malformed exponent in number at line {line}");
            }
            BumpToken();
            string s = text.Substring(start, pos - start);
            if (!double.TryParse(s, NumberStyles.Float, CultureInfo.InvariantCulture, out double val))
                throw new FormatException($"Invalid number '{s}' at line {line}");
            return val;
        }

        string ParseIdentifier()
        {
            if (pos >= text.Length || !IsIdentStart(text[pos]))
                throw new FormatException($"Expected identifier at line {line}");
            int start = pos++;
            while (pos < text.Length && IsIdentPart(text[pos]))
                pos++;
            BumpToken();
            return text.Substring(start, pos - start);
        }

        static bool IsIdentStart(char c) => char.IsLetter(c) || c == '_' || c == '$';
        static bool IsIdentPart(char c) => char.IsLetterOrDigit(c) || c == '_' || c == '$';

        void Expect(char expected)
        {
            if (pos >= text.Length || text[pos] != expected)
                throw new FormatException($"Expected '{expected}' at line {line}");
            pos++;
            BumpToken();
        }

        void BumpToken()
        {
            if (++tokenCount > MaxTokens)
                throw new FormatException($"CSG token count exceeds limit {MaxTokens}");
        }

        void SkipWhitespaceAndComments()
        {
            while (pos < text.Length) {
                char c = text[pos];
                if (c == ' ' || c == '\t' || c == '\r') {
                    pos++;
                } else if (c == '\n') {
                    pos++;
                    line++;
                } else if (c == '/' && pos + 1 < text.Length && text[pos + 1] == '/') {
                    pos += 2;
                    while (pos < text.Length && text[pos] != '\n') pos++;
                } else if (c == '/' && pos + 1 < text.Length && text[pos + 1] == '*') {
                    pos += 2;
                    bool closed = false;
                    while (pos + 1 < text.Length) {
                        if (text[pos] == '\n') line++;
                        if (text[pos] == '*' && text[pos + 1] == '/') {
                            pos += 2;
                            closed = true;
                            break;
                        }
                        pos++;
                    }
                    if (!closed)
                        throw new FormatException($"Unterminated block comment at line {line}");
                } else {
                    break;
                }
            }
        }
    }
}
