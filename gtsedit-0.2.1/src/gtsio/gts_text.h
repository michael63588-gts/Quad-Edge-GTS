// gts_text.h - GTS text file reader/writer that keeps per-record extra data.
//
// Standalone C++17 (no libgts dependency) so it can be unit-tested on its own.
// The surface model (surface_model.h) converts between this document form and a
// libgts GtsSurface.
//
// GTS text format (as read by libgts gts_surface_read):
//   [# comments]
//   nv ne nf [SurfaceClass FaceClass EdgeClass VertexClass]
//   x y z [extra...]          nv vertex lines
//   v1 v2 [extra...]          ne edge lines, 1-based vertex indices
//   e1 e2 e3 [extra...]       nf face lines, 1-based edge indices
// '#' starts a comment that runs to the end of the line. Extra data on a line
// may continue onto following lines while a '{' ... '}' block is open.
#pragma once

#include <string>
#include <vector>
#include <istream>
#include <ostream>

namespace gtsio {

struct Vertex { double x = 0, y = 0, z = 0; std::string extra; };
struct Edge   { int v1 = 0, v2 = 0; std::string extra; };        // 0-based
struct Face   { int e1 = 0, e2 = 0, e3 = 0; std::string extra; }; // 0-based

struct Document {
    std::vector<std::string> leadingComments;  // comment lines before header, without '#'
    std::vector<std::string> headerClasses;    // e.g. GtsSurface GtsFace GtsEdge GtsVertex
    std::vector<Vertex> vertices;
    std::vector<Edge>   edges;
    std::vector<Face>   faces;
};

struct ReadResult {
    bool ok = false;
    int  line = 0;          // 1-based line of the error, 0 if ok
    std::string message;    // error text, or warnings if ok
};

// Reads a GTS text document. Accepts nf == 0 (vertices + edges only, the
// input form used by the GTS 'delaunay' example). Rejects GtsVertexBinary.
ReadResult read(std::istream& in, Document& doc);
ReadResult readFile(const std::string& path, Document& doc);

struct WriteOptions {
    bool writeExtras = true;          // false: plain x y z / v1 v2 / e1 e2 e3 only
    bool writeHeaderClasses = true;   // write the four class names after the counts
    bool writeComments = true;
};

// Writes numbers with the shortest text that reads back to the same double.
void write(std::ostream& out, const Document& doc, const WriteOptions& opt = {});
bool writeFile(const std::string& path, const Document& doc,
               const WriteOptions& opt = {}, std::string* error = nullptr);

// Shortest round-trip formatting of a double.
std::string formatDouble(double v);

// ---- Constraint marker convention -----------------------------------------
// GTS itself has no per-edge constraint marker: the 'delaunay' example treats
// every edge of its input as a constraint and writes plain edges on output.
// This editor marks constraint edges with a trailing token on the edge line:
//     v1 v2 C        [other extra data...]
//     v1 v2 C:<tag>  [other extra data...]   (tag: any text without spaces)
// The edge direction v1 -> v2 is the constraint's orientation (it decides
// which side is a hole when holes are removed), so it is always preserved.
// Stock libgts readers ignore the extra tokens (GtsEdge has no read method),
// so files stay loadable by other GTS tools.
struct ConstraintMark {
    bool isConstraint = false;
    std::string tag;     // optional identifier following the marker
    std::string rest;    // any remaining extra data, preserved
};
ConstraintMark parseConstraintMark(const std::string& edgeExtra);
std::string    formatConstraintMark(const ConstraintMark& m);

// Validates topology: edge endpoints distinct, face edges form a triangle.
// Returns empty string when valid, else a description of the first problem.
std::string validate(const Document& doc);

} // namespace gtsio
