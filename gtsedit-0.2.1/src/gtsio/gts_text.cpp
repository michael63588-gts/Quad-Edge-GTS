// gts_text.cpp - see gts_text.h
#include "gts_text.h"

#include <charconv>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <sstream>
#include <system_error>

namespace gtsio {

namespace {

bool isSpace(char c) { return c == ' ' || c == '\t' || c == '\r' || c == '\n' || c == '\f' || c == '\v'; }

std::string trim(const std::string& s)
{
    size_t b = 0, e = s.size();
    while (b < e && isSpace(s[b])) ++b;
    while (e > b && isSpace(s[e - 1])) --e;
    return s.substr(b, e - b);
}

// Removes a '#' comment. Returns the comment text (without '#') via *comment.
std::string stripComment(const std::string& line, std::string* comment = nullptr)
{
    size_t p = line.find('#');
    if (p == std::string::npos) return line;
    if (comment) *comment = line.substr(p + 1);
    return line.substr(0, p);
}

int braceBalance(const std::string& s)
{
    int b = 0;
    for (char c : s) { if (c == '{') ++b; else if (c == '}') --b; }
    return b;
}

// Splits off the first n whitespace-separated tokens; the remainder (trimmed)
// is returned in *rest. Returns false if fewer than n tokens.
bool splitTokens(const std::string& s, size_t n, std::vector<std::string>& toks, std::string* rest)
{
    toks.clear();
    size_t i = 0;
    while (toks.size() < n) {
        while (i < s.size() && isSpace(s[i])) ++i;
        if (i >= s.size()) return false;
        size_t j = i;
        while (j < s.size() && !isSpace(s[j])) ++j;
        toks.push_back(s.substr(i, j - i));
        i = j;
    }
    if (rest) *rest = trim(s.substr(i));
    return true;
}

bool parseDouble(const std::string& t, double& v)
{
    const char* b = t.data();
    const char* e = b + t.size();
    if (b != e && *b == '+') ++b;                 // from_chars rejects a leading '+'
    auto r = std::from_chars(b, e, v);
    return r.ec == std::errc() && r.ptr == e;
}

bool parseInt(const std::string& t, long long& v)
{
    const char* b = t.data();
    const char* e = b + t.size();
    if (b != e && *b == '+') ++b;
    auto r = std::from_chars(b, e, v);
    return r.ec == std::errc() && r.ptr == e;
}

// Reads logical records: comment-stripped, non-blank lines, joined across
// lines while a '{' block is open.
class RecordReader {
public:
    explicit RecordReader(std::istream& in) : in_(in) {}

    // Returns false at end of input. *line receives the first physical line.
    bool next(std::string& rec, int* line, std::vector<std::string>* comments = nullptr)
    {
        rec.clear();
        std::string raw;
        int balance = 0;
        bool have = false;
        while (std::getline(in_, raw)) {
            ++lineNo_;
            std::string comment;
            bool hadComment = raw.find('#') != std::string::npos;
            std::string body = stripComment(raw, &comment);
            if (!have) {
                if (trim(body).empty()) {
                    if (hadComment && comments) comments->push_back(comment);
                    continue;
                }
                have = true;
                *line = lineNo_;
                rec = body;
            } else {
                rec += ' ';
                rec += body;
            }
            balance += braceBalance(body);
            if (balance <= 0) return true;
        }
        return have;   // unterminated '{' block at EOF: return what we have
    }
    int lineNo() const { return lineNo_; }

private:
    std::istream& in_;
    int lineNo_ = 0;
};

ReadResult fail(int line, const std::string& msg)
{
    ReadResult r;
    r.ok = false;
    r.line = line;
    r.message = msg;
    return r;
}

} // namespace

std::string formatDouble(double v)
{
    if (std::isnan(v)) return "nan";
    if (std::isinf(v)) return v > 0 ? "inf" : "-inf";
    char buf[64];
    auto r = std::to_chars(buf, buf + sizeof buf, v);   // shortest round-trip
    std::string s(buf, r.ptr);
    if (s == "-0") s = "0";
    return s;
}

ReadResult read(std::istream& in, Document& doc)
{
    doc = Document();
    RecordReader rr(in);
    std::string rec, rest;
    std::vector<std::string> tok;
    int line = 0;

    if (!rr.next(rec, &line, &doc.leadingComments))
        return fail(rr.lineNo(), "empty file: expecting the header 'nv ne nf'");

    long long nv, ne, nf;
    if (!splitTokens(rec, 3, tok, &rest) || !parseInt(tok[0], nv) ||
        !parseInt(tok[1], ne) || !parseInt(tok[2], nf) || nv < 0 || ne < 0 || nf < 0)
        return fail(line, "header must start with three non-negative integers: nv ne nf");

    {
        std::istringstream hs(rest);
        std::string c;
        while (hs >> c) doc.headerClasses.push_back(c);
        if (!doc.headerClasses.empty() && doc.headerClasses.size() != 4)
            return fail(line, "header class names: expecting 4 (surface face edge vertex), found " +
                                  std::to_string(doc.headerClasses.size()));
        if (doc.headerClasses.size() == 4 && doc.headerClasses[3] == "GtsVertexBinary")
            return fail(line, "binary vertex data (GtsVertexBinary) is not supported");
    }

    doc.vertices.reserve(static_cast<size_t>(nv));
    for (long long i = 0; i < nv; ++i) {
        if (!rr.next(rec, &line))
            return fail(rr.lineNo(), "unexpected end of file: read " + std::to_string(i) +
                                         " of " + std::to_string(nv) + " vertices");
        Vertex v;
        if (!splitTokens(rec, 3, tok, &v.extra) || !parseDouble(tok[0], v.x) ||
            !parseDouble(tok[1], v.y) || !parseDouble(tok[2], v.z))
            return fail(line, "vertex " + std::to_string(i + 1) + ": expecting 'x y z'");
        doc.vertices.push_back(std::move(v));
    }

    doc.edges.reserve(static_cast<size_t>(ne));
    for (long long i = 0; i < ne; ++i) {
        if (!rr.next(rec, &line))
            return fail(rr.lineNo(), "unexpected end of file: read " + std::to_string(i) +
                                         " of " + std::to_string(ne) + " edges");
        Edge e;
        long long a, b;
        if (!splitTokens(rec, 2, tok, &e.extra) || !parseInt(tok[0], a) || !parseInt(tok[1], b))
            return fail(line, "edge " + std::to_string(i + 1) + ": expecting 'v1 v2'");
        if (a < 1 || a > nv || b < 1 || b > nv)
            return fail(line, "edge " + std::to_string(i + 1) + ": vertex index out of range 1.." +
                                  std::to_string(nv));
        e.v1 = static_cast<int>(a - 1);
        e.v2 = static_cast<int>(b - 1);
        doc.edges.push_back(std::move(e));
    }

    doc.faces.reserve(static_cast<size_t>(nf));
    for (long long i = 0; i < nf; ++i) {
        if (!rr.next(rec, &line))
            return fail(rr.lineNo(), "unexpected end of file: read " + std::to_string(i) +
                                         " of " + std::to_string(nf) + " faces");
        Face f;
        long long a, b, c;
        if (!splitTokens(rec, 3, tok, &f.extra) || !parseInt(tok[0], a) ||
            !parseInt(tok[1], b) || !parseInt(tok[2], c))
            return fail(line, "face " + std::to_string(i + 1) + ": expecting 'e1 e2 e3'");
        if (a < 1 || a > ne || b < 1 || b > ne || c < 1 || c > ne)
            return fail(line, "face " + std::to_string(i + 1) + ": edge index out of range 1.." +
                                  std::to_string(ne));
        f.e1 = static_cast<int>(a - 1);
        f.e2 = static_cast<int>(b - 1);
        f.e3 = static_cast<int>(c - 1);
        doc.faces.push_back(std::move(f));
    }

    ReadResult r;
    r.ok = true;
    if (rr.next(rec, &line))
        r.message = "ignored data after the last record (line " + std::to_string(line) + ")";
    return r;
}

ReadResult readFile(const std::string& path, Document& doc)
{
    std::ifstream f(path, std::ios::binary);
    if (!f) return fail(0, "cannot open " + path);
    return read(f, doc);
}

void write(std::ostream& out, const Document& doc, const WriteOptions& opt)
{
    if (opt.writeComments)
        for (const auto& c : doc.leadingComments) out << '#' << c << '\n';

    out << doc.vertices.size() << ' ' << doc.edges.size() << ' ' << doc.faces.size();
    if (opt.writeHeaderClasses) {
        if (doc.headerClasses.size() == 4)
            for (const auto& c : doc.headerClasses) out << ' ' << c;
        else
            out << " GtsSurface GtsFace GtsEdge GtsVertex";
    }
    out << '\n';

    auto extra = [&](const std::string& e) {
        if (opt.writeExtras && !e.empty()) out << ' ' << e;
        out << '\n';
    };
    for (const auto& v : doc.vertices) {
        out << formatDouble(v.x) << ' ' << formatDouble(v.y) << ' ' << formatDouble(v.z);
        extra(v.extra);
    }
    for (const auto& e : doc.edges) {
        out << e.v1 + 1 << ' ' << e.v2 + 1;
        extra(e.extra);
    }
    for (const auto& f : doc.faces) {
        out << f.e1 + 1 << ' ' << f.e2 + 1 << ' ' << f.e3 + 1;
        extra(f.extra);
    }
}

bool writeFile(const std::string& path, const Document& doc, const WriteOptions& opt,
               std::string* error)
{
    // Write to a temporary file first so a failed save never truncates the original.
    const std::string tmp = path + ".tmp";
    {
        std::ofstream f(tmp, std::ios::binary | std::ios::trunc);
        if (!f) { if (error) *error = "cannot write " + tmp; return false; }
        write(f, doc, opt);
        f.flush();
        if (!f) { if (error) *error = "write failed for " + tmp; return false; }
    }
    std::remove(path.c_str());   // std::rename does not overwrite on Windows
    if (std::rename(tmp.c_str(), path.c_str()) != 0) {
        if (error) *error = "cannot replace " + path + " (new data left in " + tmp + ")";
        return false;
    }
    return true;
}

ConstraintMark parseConstraintMark(const std::string& edgeExtra)
{
    ConstraintMark m;
    std::vector<std::string> tok;
    std::string rest;
    if (!splitTokens(edgeExtra, 1, tok, &rest)) { m.rest = trim(edgeExtra); return m; }
    const std::string& t = tok[0];
    if (t == "C") {
        m.isConstraint = true;
        m.rest = rest;
    } else if (t.size() > 2 && t[0] == 'C' && t[1] == ':') {
        m.isConstraint = true;
        m.tag = t.substr(2);
        m.rest = rest;
    } else {
        m.rest = trim(edgeExtra);
    }
    return m;
}

std::string formatConstraintMark(const ConstraintMark& m)
{
    std::string s;
    if (m.isConstraint) s = m.tag.empty() ? "C" : "C:" + m.tag;
    if (!m.rest.empty()) { if (!s.empty()) s += ' '; s += m.rest; }
    return s;
}

std::string validate(const Document& doc)
{
    for (size_t i = 0; i < doc.edges.size(); ++i)
        if (doc.edges[i].v1 == doc.edges[i].v2)
            return "edge " + std::to_string(i + 1) + " joins vertex " +
                   std::to_string(doc.edges[i].v1 + 1) + " to itself";
    for (size_t i = 0; i < doc.faces.size(); ++i) {
        const Face& f = doc.faces[i];
        const int ids[3] = { f.e1, f.e2, f.e3 };
        if (f.e1 == f.e2 || f.e2 == f.e3 || f.e1 == f.e3)
            return "face " + std::to_string(i + 1) + " uses the same edge twice";
        // each vertex of the three edges must appear exactly twice
        int vs[6], n = 0;
        for (int k = 0; k < 3; ++k) { vs[n++] = doc.edges[ids[k]].v1; vs[n++] = doc.edges[ids[k]].v2; }
        for (int a = 0; a < 6; ++a) {
            int count = 0;
            for (int b = 0; b < 6; ++b) if (vs[b] == vs[a]) ++count;
            if (count != 2)
                return "face " + std::to_string(i + 1) + ": its three edges do not form a triangle";
        }
    }
    return {};
}

} // namespace gtsio
