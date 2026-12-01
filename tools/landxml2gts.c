/* GTS - Library for the manipulation of triangulated surfaces
 * landxml2gts: LandXML surfaces to GTS files.
 *
 * This library is free software; you can redistribute it and/or
 * modify it under the terms of the GNU Library General Public
 * License as published by the Free Software Foundation; either
 * version 2 of the License, or (at your option) any later version.
 *
 * This library is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
 * Library General Public License for more details.
 *
 * You should have received a copy of the GNU Library General Public
 * License along with this library; if not, write to the
 * Free Software Foundation, Inc., 59 Temple Place - Suite 330,
 * Boston, MA 02111-1307, USA.
 */

/*
 * landxml2gts reads a LandXML 1.x/2.0 file and writes every TIN surface
 * (Surfaces/Surface/Definition with Pnts/P and Faces/F) to its own GTS
 * file, named after the surface: "Existing Ground" -> Existing_Ground.gts.
 * Breaklines of a surface (SourceData/Breaklines/Breakline) become
 * constraint edges, marked the way gtsedit (Visual Mesh Edit) marks them.
 *
 * Everything else in the file (CgPoints, alignments, profiles, parcels,
 * boundaries...) is read past and ignored.
 *
 * GTS files written
 * -----------------
 *   nVertices nEdges nFaces
 *   x y z        nVertices lines, x = Easting, y = Northing, z = Elevation
 *   v1 v2        nEdges lines, 1-based vertex numbers
 *   e1 e2 e3     nFaces lines, 1-based edge numbers
 *
 * Breaklines
 * ----------
 * Each breakline (PntList3D or PntList2D, "Northing Easting [Elevation]")
 * is matched to the TIN: every breakline point is matched to the TIN point
 * at the same Northing/Easting (within -e TOL, default 0.001), and every
 * breakline segment to the TIN edge joining those points, or to the chain
 * of TIN edges through TIN points lying on the segment. Those edges are
 * written as constraints, in the direction of the breakline:
 *
 *   v1 v2 C:Pad_Ridge     (C:<breakline name>, or just C without a name)
 *
 * GTS has no constraint marker of its own: gts_surface_read() ignores
 * the extra token (GtsEdge has no read method), so these files still load
 * in every GTS program; gtsedit reads the marks back as constraints.
 * brkType="proximity" breaklines only add points, so they make no
 * constraints. A breakline point with no TIN point is added as a new
 * vertex, and a segment that is not on TIN edges is written as an extra
 * constraint edge outside the faces; both are reported, and gtsedit shows
 * such constraints as "not in surface" until the surface is re-triangulated
 * (Mesh > Rebuild constrained Delaunay). Breaklines that cross each other
 * away from a shared point, and edges used by more than two faces, are
 * reported too. -b ignores breaklines.
 *
 * A surface with breaklines but no faces is written as the input of the
 * GTS 'delaunay' example: its points and breakline edges, no faces and no
 * marks (every edge of such a file is a constraint).
 *
 * LandXML gives coordinates as "Northing Easting Elevation"; they are
 * swapped to x = Easting, y = Northing so that the surface is not mirrored.
 * Only the points used by a face are written (gts_surface_read() drops
 * unused vertices anyway), numbered in the order of the LandXML file.
 * Each face is written as the edges a-b, b-c, c-a, so consecutive edges
 * share a vertex. By default every face is turned to face up (normal +z,
 * counter-clockwise in x-y), whatever the convention of the program that
 * wrote the LandXML file; -k keeps the LandXML vertex order. Invisible
 * faces (i="1": holes, outside the boundary) are left out unless -i.
 *
 * The output is the same from run to run: it depends only on the input.
 *
 * Implementation: a small streaming XML reader (below) feeds a handler
 * that buffers one surface at a time, so memory use is that of the largest
 * surface, not of the file. The program calls neither GLib nor the GTS
 * library (the builds link it like the other tools); it is portable C89 so
 * that every build of qegts (autotools, CMake, MSVC, Open Watcom) compiles
 * it as is.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "config.h"
#ifdef HAVE_GETOPT_H
#  include <getopt.h>
#endif /* HAVE_GETOPT_H */
#ifdef HAVE_UNISTD_H
#  include <unistd.h>
#endif /* HAVE_UNISTD_H */

#define PROGRAM    "landxml2gts"
#define MAX_DEPTH  256        /* deepest element nesting accepted */
#define NAME_LEN   64         /* element names, file-name bases */
#define STR_LEN    256        /* attribute values kept */
#define PATH_LEN   512        /* output prefix */

/* ====================================================================
 * Streaming XML reader
 *
 * Elements, attributes (' or " quoted), self-closing tags, predefined and
 * numeric character entities (decoded to UTF-8), CDATA, comments,
 * processing instructions, DOCTYPE (skipped), a UTF-8 BOM, and end-tag
 * matching. No DTD validation, custom entities or UTF-16.
 * ==================================================================== */

#define XML_OK          0
#define XML_ERR_MEM     1
#define XML_ERR_SYNTAX  2
#define XML_ERR_ABORT   3
#define XML_ERR_IO      4

#define RD_BUFSZ        32768
#define MAX_ATTRS       128

/* Callbacks return 0 to go on, non-zero to stop the parse. attrs is a
 * NULL-terminated list of name/value pairs. Text may come in pieces. */
typedef int (*xml_start_fn) (void * ud, const char * name,
                             const char ** attrs);
typedef int (*xml_end_fn) (void * ud, const char * name);
typedef int (*xml_text_fn) (void * ud, const char * text, size_t len);

typedef struct {
  xml_start_fn on_start;
  xml_end_fn   on_end;
  xml_text_fn  on_text;
  void *       ud;
} XmlHandler;

typedef struct {
  char * p;
  size_t n, cap;
} DStr;

static int ds_reserve (DStr * s, size_t need)
{
  size_t ncap;
  char * np;
  if (need <= s->cap)
    return 1;
  ncap = s->cap ? s->cap : 256;
  while (ncap < need)
    ncap *= 2;
  np = (char *) realloc (s->p, ncap);
  if (np == NULL)
    return 0;
  s->p = np;
  s->cap = ncap;
  return 1;
}

static int ds_putc (DStr * s, int c)
{
  if (s->n + 2 > s->cap && !ds_reserve (s, s->n + 2))
    return 0;
  s->p[s->n++] = (char) c;
  s->p[s->n] = '\0';
  return 1;
}

static int ds_puts (DStr * s, const char * str)
{
  while (*str)
    if (!ds_putc (s, (unsigned char) *str++))
      return 0;
  return 1;
}

static void ds_clear (DStr * s)
{
  s->n = 0;
  if (s->p)
    s->p[0] = '\0';
}

static void ds_free (DStr * s)
{
  free (s->p);
  s->p = NULL;
  s->n = s->cap = 0;
}

typedef struct {
  FILE *              fp;
  unsigned char       buf[RD_BUFSZ];
  size_t              len, pos;
  int                 back;       /* pushed-back character, or -2 */
  long                line;
  const XmlHandler *  h;

  DStr                text;       /* pending character data */
  DStr                name;       /* element name */
  DStr                pool;       /* attribute names and values */
  DStr                stk;        /* open elements, '\0'-separated */
  size_t *            stkoff;
  size_t              depth, stkcap;

  size_t              attr_off[MAX_ATTRS * 2];
  const char *        attrs[MAX_ATTRS * 2 + 1];

  int                 status;
  char                err[160];
} Rd;

static int rd_get (Rd * r)
{
  int c;
  if (r->back != -2) {
    c = r->back;
    r->back = -2;
    return c;
  }
  if (r->pos >= r->len) {
    r->len = fread (r->buf, 1, RD_BUFSZ, r->fp);
    r->pos = 0;
    if (r->len == 0)
      return EOF;
  }
  c = r->buf[r->pos++];
  if (c == '\n')
    r->line++;
  return c;
}

static void rd_unget (Rd * r, int c)
{
  r->back = c;
}

static int is_ws (int c)
{
  return c == ' ' || c == '\t' || c == '\r' || c == '\n';
}

static int is_name_char (int c)
{
  return c != EOF && !is_ws (c) && c != '/' && c != '>' && c != '='
    && c != '<' && c != '"' && c != '\'';
}

static int fail (Rd * r, int code, const char * msg)
{
  if (r->status == XML_OK) {
    r->status = code;
    strncpy (r->err, msg, sizeof (r->err) - 1);
    r->err[sizeof (r->err) - 1] = '\0';
  }
  return 0;
}

static int put_utf8 (DStr * s, unsigned long cp)
{
  if (cp < 0x80UL)
    return ds_putc (s, (int) cp);
  if (cp < 0x800UL)
    return ds_putc (s, (int) (0xC0 | (cp >> 6)))
      && ds_putc (s, (int) (0x80 | (cp & 0x3F)));
  if (cp < 0x10000UL)
    return ds_putc (s, (int) (0xE0 | (cp >> 12)))
      && ds_putc (s, (int) (0x80 | ((cp >> 6) & 0x3F)))
      && ds_putc (s, (int) (0x80 | (cp & 0x3F)));
  if (cp < 0x110000UL)
    return ds_putc (s, (int) (0xF0 | (cp >> 18)))
      && ds_putc (s, (int) (0x80 | ((cp >> 12) & 0x3F)))
      && ds_putc (s, (int) (0x80 | ((cp >> 6) & 0x3F)))
      && ds_putc (s, (int) (0x80 | (cp & 0x3F)));
  return ds_putc (s, '?');
}

/* after '&': appends the decoded entity to out */
static int read_entity (Rd * r, DStr * out)
{
  char ent[16];
  int n = 0, c;

  for (;;) {
    c = rd_get (r);
    if (c == ';')
      break;
    if (c == EOF || n >= 12 || c == '<' || c == '&' || is_ws (c)
        || c == '"' || c == '\'') {
      /* not an entity: kept as written */
      ent[n] = '\0';
      rd_unget (r, c);
      return ds_putc (out, '&') && ds_puts (out, ent);
    }
    ent[n++] = (char) c;
  }
  ent[n] = '\0';

  if (strcmp (ent, "amp") == 0)  return ds_putc (out, '&');
  if (strcmp (ent, "lt") == 0)   return ds_putc (out, '<');
  if (strcmp (ent, "gt") == 0)   return ds_putc (out, '>');
  if (strcmp (ent, "quot") == 0) return ds_putc (out, '"');
  if (strcmp (ent, "apos") == 0) return ds_putc (out, '\'');
  if (ent[0] == '#') {
    unsigned long cp;
    char * endp;
    if (ent[1] == 'x' || ent[1] == 'X')
      cp = strtoul (ent + 2, &endp, 16);
    else
      cp = strtoul (ent + 1, &endp, 10);
    if (*endp == '\0' && endp != ent + 1)
      return put_utf8 (out, cp);
  }
  return ds_putc (out, '&') && ds_puts (out, ent) && ds_putc (out, ';');
}

static int stk_push (Rd * r, const char * name)
{
  if (r->depth >= r->stkcap) {
    size_t ncap = r->stkcap ? r->stkcap * 2 : 64;
    size_t * np = (size_t *) realloc (r->stkoff, ncap * sizeof (size_t));
    if (np == NULL)
      return fail (r, XML_ERR_MEM, "out of memory");
    r->stkoff = np;
    r->stkcap = ncap;
  }
  r->stkoff[r->depth++] = r->stk.n;
  if (!ds_puts (&r->stk, name) || !ds_putc (&r->stk, '\0'))
    return fail (r, XML_ERR_MEM, "out of memory");
  return 1;
}

static int stk_pop (Rd * r, const char * name)
{
  const char * top;
  if (r->depth == 0)
    return fail (r, XML_ERR_SYNTAX, "end tag without a start tag");
  top = r->stk.p + r->stkoff[r->depth - 1];
  if (strcmp (top, name) != 0) {
    char msg[160];
    sprintf (msg, "mismatched end tag </%.50s>, expected </%.50s>",
             name, top);
    return fail (r, XML_ERR_SYNTAX, msg);
  }
  r->stk.n = r->stkoff[--r->depth];
  r->stk.p[r->stk.n] = '\0';
  return 1;
}

static int flush_text (Rd * r)
{
  if (r->text.n > 0) {
    if (r->depth > 0 && r->h->on_text
        && r->h->on_text (r->h->ud, r->text.p, r->text.n))
      return fail (r, XML_ERR_ABORT, "stopped");
    ds_clear (&r->text);
  }
  return 1;
}

static int skip_pi (Rd * r)
{
  int c, prev = 0;
  while ((c = rd_get (r)) != EOF) {
    if (c == '>' && prev == '?')
      return 1;
    prev = c;
  }
  return fail (r, XML_ERR_SYNTAX, "unterminated processing instruction");
}

static int skip_comment (Rd * r)
{
  int c, p1 = 0, p2 = 0;
  while ((c = rd_get (r)) != EOF) {
    if (c == '>' && p1 == '-' && p2 == '-')
      return 1;
    p2 = p1;
    p1 = c;
  }
  return fail (r, XML_ERR_SYNTAX, "unterminated comment");
}

static int read_cdata (Rd * r)
{
  int c, p1 = 0, p2 = 0;
  while ((c = rd_get (r)) != EOF) {
    if (c == '>' && p1 == ']' && p2 == ']') {
      r->text.n -= 2;                 /* drop the "]]" already copied */
      r->text.p[r->text.n] = '\0';
      return 1;
    }
    if (!ds_putc (&r->text, c))
      return fail (r, XML_ERR_MEM, "out of memory");
    p2 = p1;
    p1 = c;
  }
  return fail (r, XML_ERR_SYNTAX, "unterminated CDATA section");
}

static int skip_doctype (Rd * r)
{
  int c, depth = 0, quote = 0;
  while ((c = rd_get (r)) != EOF) {
    if (quote) {
      if (c == quote)
        quote = 0;
    }
    else if (c == '"' || c == '\'')
      quote = c;
    else if (c == '[')
      depth++;
    else if (c == ']')
      depth--;
    else if (c == '>' && depth <= 0)
      return 1;
  }
  return fail (r, XML_ERR_SYNTAX, "unterminated DOCTYPE");
}

static int parse_bang (Rd * r)
{
  int c = rd_get (r);
  if (c == '-') {
    if (rd_get (r) != '-')
      return fail (r, XML_ERR_SYNTAX, "malformed comment");
    return skip_comment (r);
  }
  if (c == '[') {
    const char * want = "CDATA[";
    while (*want)
      if (rd_get (r) != *want++)
        return fail (r, XML_ERR_SYNTAX, "malformed CDATA section");
    return read_cdata (r);
  }
  return skip_doctype (r);
}

static int parse_end_tag (Rd * r)
{
  int c;
  ds_clear (&r->name);
  while (is_name_char (c = rd_get (r)))
    if (!ds_putc (&r->name, c))
      return fail (r, XML_ERR_MEM, "out of memory");
  while (is_ws (c))
    c = rd_get (r);
  if (c != '>')
    return fail (r, XML_ERR_SYNTAX, "malformed end tag");
  if (r->name.n == 0)
    return fail (r, XML_ERR_SYNTAX, "empty end tag");
  if (!stk_pop (r, r->name.p))
    return 0;
  if (r->h->on_end && r->h->on_end (r->h->ud, r->name.p))
    return fail (r, XML_ERR_ABORT, "stopped");
  return 1;
}

static int parse_start_tag (Rd * r, int first)
{
  int c, q, nattr = 0, empty = 0, i;

  ds_clear (&r->name);
  ds_clear (&r->pool);
  if (!ds_putc (&r->name, first))
    return fail (r, XML_ERR_MEM, "out of memory");
  while (is_name_char (c = rd_get (r)))
    if (!ds_putc (&r->name, c))
      return fail (r, XML_ERR_MEM, "out of memory");

  for (;;) {
    while (is_ws (c))
      c = rd_get (r);
    if (c == '>')
      break;
    if (c == '/') {
      if (rd_get (r) != '>')
        return fail (r, XML_ERR_SYNTAX, "expected '>' after '/'");
      empty = 1;
      break;
    }
    if (!is_name_char (c))
      return fail (r, XML_ERR_SYNTAX, "malformed start tag");
    if (nattr >= MAX_ATTRS)
      return fail (r, XML_ERR_SYNTAX, "too many attributes");

    r->attr_off[nattr * 2] = r->pool.n;             /* name */
    if (!ds_putc (&r->pool, c))
      return fail (r, XML_ERR_MEM, "out of memory");
    while (is_name_char (c = rd_get (r)))
      if (!ds_putc (&r->pool, c))
        return fail (r, XML_ERR_MEM, "out of memory");
    if (!ds_putc (&r->pool, '\0'))
      return fail (r, XML_ERR_MEM, "out of memory");

    while (is_ws (c))
      c = rd_get (r);
    if (c != '=')
      return fail (r, XML_ERR_SYNTAX, "expected '=' after attribute name");
    c = rd_get (r);
    while (is_ws (c))
      c = rd_get (r);
    if (c != '"' && c != '\'')
      return fail (r, XML_ERR_SYNTAX, "attribute value not quoted");
    q = c;

    r->attr_off[nattr * 2 + 1] = r->pool.n;         /* value */
    for (;;) {
      c = rd_get (r);
      if (c == EOF)
        return fail (r, XML_ERR_SYNTAX, "unterminated attribute value");
      if (c == q)
        break;
      if (c == '&') {
        if (!read_entity (r, &r->pool))
          return fail (r, XML_ERR_MEM, "out of memory");
      }
      else if (!ds_putc (&r->pool, c))
        return fail (r, XML_ERR_MEM, "out of memory");
    }
    if (!ds_putc (&r->pool, '\0'))
      return fail (r, XML_ERR_MEM, "out of memory");
    nattr++;
    c = rd_get (r);
  }

  /* the pool may have moved: the pointers are made only now */
  for (i = 0; i < nattr * 2; i++)
    r->attrs[i] = r->pool.p + r->attr_off[i];
  r->attrs[nattr * 2] = NULL;

  if (!stk_push (r, r->name.p))
    return 0;
  if (r->h->on_start && r->h->on_start (r->h->ud, r->name.p, r->attrs))
    return fail (r, XML_ERR_ABORT, "stopped");
  if (empty) {
    if (!stk_pop (r, r->name.p))
      return 0;
    if (r->h->on_end && r->h->on_end (r->h->ud, r->name.p))
      return fail (r, XML_ERR_ABORT, "stopped");
  }
  return 1;
}

static int parse_markup (Rd * r)
{
  int c = rd_get (r);
  if (c == '/')
    return flush_text (r) && parse_end_tag (r);
  if (c == '?')
    return skip_pi (r);
  if (c == '!')
    return parse_bang (r);            /* CDATA joins the pending text */
  if (c == EOF || is_ws (c))
    return fail (r, XML_ERR_SYNTAX, "malformed markup after '<'");
  return flush_text (r) && parse_start_tag (r, c);
}

static int xml_parse_file (FILE * fp, const XmlHandler * h,
                           long * err_line, char * errmsg, size_t errsz)
{
  Rd * r;
  int c, rc;

  r = (Rd *) calloc (1, sizeof (Rd));        /* large: not on the stack */
  if (r == NULL) {
    strncpy (errmsg, "out of memory", errsz - 1);
    errmsg[errsz - 1] = '\0';
    return XML_ERR_MEM;
  }
  r->fp = fp;
  r->h = h;
  r->back = -2;
  r->line = 1;
  r->status = XML_OK;

  c = rd_get (r);
  if (c == 0xEF) {                           /* UTF-8 byte order mark */
    if (rd_get (r) != 0xBB || rd_get (r) != 0xBF)
      fail (r, XML_ERR_SYNTAX, "unsupported encoding (bad byte order mark)");
    else
      c = rd_get (r);
  }
  else if (c == 0xFF || c == 0xFE)
    fail (r, XML_ERR_SYNTAX,
          "UTF-16 files are not supported; convert to UTF-8 first");

  while (c != EOF && r->status == XML_OK) {
    if (c == '<') {
      if (!parse_markup (r))
        break;
    }
    else if (c == '&') {
      if (!read_entity (r, &r->text)) {
        fail (r, XML_ERR_MEM, "out of memory");
        break;
      }
    }
    else if (r->depth > 0 && !ds_putc (&r->text, c)) {
      fail (r, XML_ERR_MEM, "out of memory");
      break;
    }
    c = rd_get (r);
  }
  if (r->status == XML_OK && ferror (fp))
    fail (r, XML_ERR_IO, "read error");
  if (r->status == XML_OK && r->depth != 0)
    fail (r, XML_ERR_SYNTAX, "unexpected end of file (unclosed elements)");

  rc = r->status;
  if (rc != XML_OK) {
    *err_line = r->line;
    strncpy (errmsg, r->err, errsz - 1);
    errmsg[errsz - 1] = '\0';
  }
  ds_free (&r->text);
  ds_free (&r->name);
  ds_free (&r->pool);
  ds_free (&r->stk);
  free (r->stkoff);
  free (r);
  return rc;
}

/* name without a namespace prefix: "lx:Surface" -> "Surface" */
static const char * xml_local_name (const char * name)
{
  const char * colon = strchr (name, ':');
  return colon ? colon + 1 : name;
}

static const char * xml_attr (const char ** attrs, const char * name)
{
  for (; attrs[0] != NULL; attrs += 2)
    if (strcmp (xml_local_name (attrs[0]), name) == 0)
      return attrs[1];
  return NULL;
}

/* ====================================================================
 * Small helpers
 * ==================================================================== */

static void copy_str (char * dst, const char * src, size_t sz)
{
  if (src == NULL)
    src = "";
  strncpy (dst, src, sz - 1);
  dst[sz - 1] = '\0';
}

static int str_ieq (const char * a, const char * b)
{
  while (*a && *b) {
    int ca = (unsigned char) *a, cb = (unsigned char) *b;
    if (ca >= 'A' && ca <= 'Z') ca += 32;
    if (cb >= 'A' && cb <= 'Z') cb += 32;
    if (ca != cb)
      return 0;
    a++;
    b++;
  }
  return *a == *b;
}

/* up to max numbers separated by blanks or commas; returns the count */
static int parse_doubles (const char * s, double * out, int max)
{
  int n = 0;
  char * end;
  while (n < max) {
    while (*s == ' ' || *s == '\t' || *s == '\r' || *s == '\n' || *s == ',')
      s++;
    if (*s == '\0')
      break;
    out[n] = strtod (s, &end);
    if (end == s)
      break;
    n++;
    s = end;
  }
  return n;
}

/* shortest fixed notation, at most 6 decimals, trailing zeros removed */
static const char * fmt_num (double v, char * buf)
{
  char * p;
  if (fabs (v) >= 1e15) {
    sprintf (buf, "%.10g", v);
    return buf;
  }
  sprintf (buf, "%.6f", v);
  p = buf + strlen (buf) - 1;
  while (p > buf && *p == '0')
    *p-- = '\0';
  if (*p == '.')
    *p = '\0';
  if (strcmp (buf, "-0") == 0)
    strcpy (buf, "0");
  return buf;
}

/* ====================================================================
 * File names from surface names
 * ==================================================================== */

typedef struct {
  char ** v;
  int     n, cap;
} NameSet;

/*
 * Turns a surface name into a file-name base: characters that are not
 * allowed (or awkward) in file names, and non-ASCII characters, become
 * '_'; runs of '_' are merged and leading/trailing ones dropped; at most
 * NAME_LEN-12 characters are kept. An empty result gives the fallback.
 * A base already used (compared without case, for Windows) gets "_2",
 * "_3", ... appended.
 */
static void make_file_base (NameSet * ns, const char * name,
                            const char * fallback, char * out)
{
  char base[NAME_LEN];
  char cand[NAME_LEN + 16];
  size_t n = 0;
  int i, k, clash;
  const unsigned char * p;

  for (p = (const unsigned char *) (name ? name : "");
       *p && n < sizeof (base) - 12; p++) {
    int c = *p;
    if (c < 32 || c >= 127 || strchr ("\\/:*?\"<>| \t.,;=[]&%$!#'`", c))
      c = '_';
    if (c == '_' && (n == 0 || base[n - 1] == '_'))
      continue;
    base[n++] = (char) c;
  }
  while (n > 0 && base[n - 1] == '_')
    n--;
  base[n] = '\0';
  if (n == 0)
    copy_str (base, fallback, sizeof (base));

  strcpy (cand, base);
  for (k = 2;; k++) {
    clash = 0;
    for (i = 0; i < ns->n; i++)
      if (str_ieq (ns->v[i], cand)) {
        clash = 1;
        break;
      }
    if (!clash)
      break;
    sprintf (cand, "%s_%d", base, k);
  }
  strcpy (out, cand);

  if (ns->n >= ns->cap) {
    int ncap = ns->cap ? ns->cap * 2 : 16;
    char ** np = (char **) realloc (ns->v, ncap * sizeof (char *));
    if (np == NULL)
      return;                           /* uniqueness is best effort */
    ns->v = np;
    ns->cap = ncap;
  }
  ns->v[ns->n] = (char *) malloc (strlen (cand) + 1);
  if (ns->v[ns->n] != NULL) {
    strcpy (ns->v[ns->n], cand);
    ns->n++;
  }
}

static void names_free (NameSet * ns)
{
  int i;
  for (i = 0; i < ns->n; i++)
    free (ns->v[i]);
  free (ns->v);
  ns->v = NULL;
  ns->n = ns->cap = 0;
}

/* ====================================================================
 * One surface in memory
 * ==================================================================== */

typedef struct {
  unsigned long id;     /* LandXML point id */
  long          idx1;   /* point index + 1; 0 = empty slot */
} IdEnt;

typedef struct {
  char     tag[NAME_LEN];  /* breakline name made safe for a C:<tag> mark */
  long     first, count;   /* its points in SurfBuf.bxyz */
  int      proximity;      /* brkType="proximity": points only */
  int      dim;            /* 2 (PntList2D) or 3 (PntList3D) */
} Brk;

typedef struct {
  double * xyz;         /* N, E, Z of each point, in file order */
  long     nv, capv;
  long *   tri;         /* 3 point indices (0-based) per face */
  long     nf, capf;
  IdEnt *  ids;
  size_t   idcap, idcount;
  long     badRef, badId, dupId, degen, invis, flipped;
  int      oom;
  double * bxyz;        /* breakline points, N E Z */
  long     nbp, capbp;
  Brk *    brk;
  int      nbrk, capbrk;
  int      inBrk;       /* inside a Breakline element */
  long     brkOdd;      /* point lists not made of whole points */
} SurfBuf;

typedef struct {        /* what happened to the breaklines of a surface */
  long   segs, marked, walked, extra, added, snapped, zdiff;
  long   shared, crossings, nonManifold, proxPts, empty;
  double zdiffMax;
  int    crossSkipped;
} BrkStats;

static size_t hash_ul (unsigned long v)
{
  v = (v ^ (v >> 16)) * 0x45D9F3BUL;
  v = (v ^ (v >> 16)) & 0xFFFFFFFFUL;
  return (size_t) v;
}

static void sb_reset (SurfBuf * s)
{
  s->nv = s->nf = 0;
  s->idcount = 0;
  if (s->ids != NULL)
    memset (s->ids, 0, s->idcap * sizeof (IdEnt));
  s->badRef = s->badId = s->dupId = s->degen = s->invis = s->flipped = 0;
  s->oom = 0;
  s->nbp = 0;
  s->nbrk = 0;
  s->inBrk = 0;
  s->brkOdd = 0;
}

static void sb_free (SurfBuf * s)
{
  free (s->xyz);
  free (s->tri);
  free (s->ids);
  free (s->bxyz);
  free (s->brk);
  memset (s, 0, sizeof (*s));
}

static int sb_id_grow (SurfBuf * s)
{
  size_t ncap = s->idcap ? s->idcap * 2 : 4096, i, j;
  IdEnt * nt = (IdEnt *) calloc (ncap, sizeof (IdEnt));
  if (nt == NULL)
    return 0;
  for (i = 0; i < s->idcap; i++) {
    if (s->ids[i].idx1 == 0)
      continue;
    j = hash_ul (s->ids[i].id) & (ncap - 1);
    while (nt[j].idx1 != 0)
      j = (j + 1) & (ncap - 1);
    nt[j] = s->ids[i];
  }
  free (s->ids);
  s->ids = nt;
  s->idcap = ncap;
  return 1;
}

static long sb_find (const SurfBuf * s, unsigned long id)
{
  size_t j;
  if (s->idcap == 0)
    return -1;
  j = hash_ul (id) & (s->idcap - 1);
  while (s->ids[j].idx1 != 0) {
    if (s->ids[j].id == id)
      return s->ids[j].idx1 - 1;
    j = (j + 1) & (s->idcap - 1);
  }
  return -1;
}

static void sb_add_point (SurfBuf * s, const char * idstr, const double * v,
                          int n)
{
  unsigned long id;
  char * end;
  size_t j;
  long k;

  if (s->oom)
    return;
  id = strtoul (idstr, &end, 10);
  if (end == idstr || *end != '\0' || n < 2) {
    s->badId++;
    return;
  }
  if ((s->idcount + 1) * 2 > s->idcap && !sb_id_grow (s)) {
    s->oom = 1;
    return;
  }
  j = hash_ul (id) & (s->idcap - 1);
  while (s->ids[j].idx1 != 0 && s->ids[j].id != id)
    j = (j + 1) & (s->idcap - 1);
  if (s->ids[j].idx1 != 0) {            /* duplicate id: the last one wins */
    k = s->ids[j].idx1 - 1;
    s->dupId++;
  }
  else {
    if (s->nv >= s->capv) {
      long ncap = s->capv ? s->capv * 2 : 4096;
      double * np = (double *) realloc (s->xyz,
                                        (size_t) ncap * 3 * sizeof (double));
      if (np == NULL) {
        s->oom = 1;
        return;
      }
      s->xyz = np;
      s->capv = ncap;
    }
    k = s->nv++;
    s->ids[j].id = id;
    s->ids[j].idx1 = k + 1;
    s->idcount++;
  }
  s->xyz[k * 3 + 0] = v[0];
  s->xyz[k * 3 + 1] = v[1];
  s->xyz[k * 3 + 2] = n > 2 ? v[2] : 0.0;
}

static void sb_add_face (SurfBuf * s, const double * v, int invisible,
                         int keep_invisible)
{
  long a, b, c;
  if (s->oom)
    return;
  if (invisible && !keep_invisible) {
    s->invis++;
    return;
  }
  a = sb_find (s, (unsigned long) v[0]);
  b = sb_find (s, (unsigned long) v[1]);
  c = sb_find (s, (unsigned long) v[2]);
  if (a < 0 || b < 0 || c < 0) {
    s->badRef++;
    return;
  }
  if (a == b || b == c || a == c) {
    s->degen++;
    return;
  }
  if (s->nf >= s->capf) {
    long ncap = s->capf ? s->capf * 2 : 8192;
    long * np = (long *) realloc (s->tri, (size_t) ncap * 3 * sizeof (long));
    if (np == NULL) {
      s->oom = 1;
      return;
    }
    s->tri = np;
    s->capf = ncap;
  }
  s->tri[s->nf * 3 + 0] = a;
  s->tri[s->nf * 3 + 1] = b;
  s->tri[s->nf * 3 + 2] = c;
  s->nf++;
}

/* Turns each face to face up (counter-clockwise in x = E, y = N).
 * Faces that are vertical in plan (no area in x-y) are left as they are. */
static void sb_orient_up (SurfBuf * s)
{
  long f;
  for (f = 0; f < s->nf; f++) {
    long * t = s->tri + f * 3;
    const double * pa = s->xyz + t[0] * 3;
    const double * pb = s->xyz + t[1] * 3;
    const double * pc = s->xyz + t[2] * 3;
    /* x = E (index 1), y = N (index 0) */
    double cross = (pb[1] - pa[1]) * (pc[0] - pa[0])
                 - (pb[0] - pa[0]) * (pc[1] - pa[1]);
    if (cross < 0.0) {
      long tmp = t[1];
      t[1] = t[2];
      t[2] = tmp;
      s->flipped++;
    }
  }
}

/* ====================================================================
 * Breaklines
 * ==================================================================== */

/* breakline name -> mark tag: letters, digits, '-', '_' and '.' are kept,
 * anything else (spaces too: the mark is one token) becomes '_' */
static void make_tag (const char * name, char * out)
{
  size_t n = 0;
  const unsigned char * p;
  for (p = (const unsigned char *) (name ? name : "");
       *p && n < NAME_LEN - 1; p++) {
    int c = *p;
    if (!((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z')
          || (c >= '0' && c <= '9') || c == '-' || c == '.'))
      c = '_';
    if (c == '_' && (n == 0 || out[n - 1] == '_'))
      continue;
    out[n++] = (char) c;
  }
  while (n > 0 && out[n - 1] == '_')
    n--;
  out[n] = '\0';
}

static void sb_begin_breakline (SurfBuf * s, const char * name,
                                const char * type)
{
  Brk * b;
  if (s->oom)
    return;
  if (s->nbrk >= s->capbrk) {
    int ncap = s->capbrk ? s->capbrk * 2 : 64;
    Brk * nb = (Brk *) realloc (s->brk, (size_t) ncap * sizeof (Brk));
    if (nb == NULL) {
      s->oom = 1;
      return;
    }
    s->brk = nb;
    s->capbrk = ncap;
  }
  b = s->brk + s->nbrk++;
  make_tag (name, b->tag);
  b->first = s->nbp;
  b->count = 0;
  b->proximity = type != NULL && str_ieq (type, "proximity");
  b->dim = 3;
  s->inBrk = 1;
}

/* the numbers of a PntList2D (dim 2) or PntList3D (dim 3) */
static void sb_add_brk_points (SurfBuf * s, const char * txt, int dim)
{
  Brk * b;
  double v[3];
  long nnum = 0;
  int k = 0;
  char * end;

  if (s->oom || !s->inBrk || s->nbrk == 0)
    return;
  b = s->brk + s->nbrk - 1;
  if (b->count == 0)
    b->dim = dim;
  for (;;) {
    while (*txt == ' ' || *txt == '\t' || *txt == '\r' || *txt == '\n'
           || *txt == ',')
      txt++;
    if (*txt == '\0')
      break;
    v[k] = strtod (txt, &end);
    if (end == txt)
      break;
    txt = end;
    nnum++;
    if (++k < dim)
      continue;
    k = 0;
    if (s->nbp >= s->capbp) {
      long ncap = s->capbp ? s->capbp * 2 : 1024;
      double * np = (double *) realloc (s->bxyz,
                                        (size_t) ncap * 3 * sizeof (double));
      if (np == NULL) {
        s->oom = 1;
        return;
      }
      s->bxyz = np;
      s->capbp = ncap;
    }
    s->bxyz[s->nbp * 3 + 0] = v[0];
    s->bxyz[s->nbp * 3 + 1] = v[1];
    s->bxyz[s->nbp * 3 + 2] = dim == 3 ? v[2] : 0.0;
    s->nbp++;
    b->count++;
  }
  if (k != 0 || (nnum % dim) != 0)
    s->brkOdd++;
}

/* --- points sorted by grid cell, to find the TIN point under a breakline
 * point. Cell numbers are kept as doubles: no overflow for large
 * coordinates and small tolerances. */

typedef struct {
  double cx, cy;
  long   idx;
} CellEnt;

static int cell_cmp (const void * pa, const void * pb)
{
  const CellEnt * a = (const CellEnt *) pa;
  const CellEnt * b = (const CellEnt *) pb;
  if (a->cx != b->cx)
    return a->cx < b->cx ? -1 : 1;
  if (a->cy != b->cy)
    return a->cy < b->cy ? -1 : 1;
  return a->idx < b->idx ? -1 : (a->idx > b->idx ? 1 : 0);
}

/* nearest point of xyz (N, E in [0], [1]) within tol of (n, e), among the
 * points listed in ce; -1 if none. tol <= 0: same coordinates only. */
static long cell_match (const CellEnt * ce, long nce, const double * xyz,
                        double cell, double tol, double n, double e,
                        double * dist)
{
  double cx = floor (n / cell), cy = floor (e / cell), bestd = 0.0;
  long best = -1;
  int i, j;

  for (i = -1; i <= 1; i++)
    for (j = -1; j <= 1; j++) {
      double kx = cx + i, ky = cy + j;
      long lo = 0, hi = nce;
      while (lo < hi) {                       /* first entry >= (kx, ky) */
        long mid = (lo + hi) / 2;
        if (ce[mid].cx < kx || (ce[mid].cx == kx && ce[mid].cy < ky))
          lo = mid + 1;
        else
          hi = mid;
      }
      for (; lo < nce && ce[lo].cx == kx && ce[lo].cy == ky; lo++) {
        long k = ce[lo].idx;
        double dn = xyz[k * 3 + 0] - n, de = xyz[k * 3 + 1] - e;
        double d = sqrt (dn * dn + de * de);
        if (tol > 0.0 ? d > tol : (dn != 0.0 || de != 0.0))
          continue;
        if (best < 0 || d < bestd) {
          best = k;
          bestd = d;
        }
      }
    }
  if (dist)
    *dist = bestd;
  return best;
}

/* --- edge table: each vertex pair once, keeping the first direction */

typedef struct { long a, b, idx1; } EdgeEnt;

typedef struct {
  EdgeEnt * eh;
  size_t    cap;      /* power of 2 */
  long *    el;       /* 2 point indices per edge, as stored */
  long      n;
} EdgeTab;

static size_t et_slot (const EdgeTab * t, long p, long q)
{
  long a = p < q ? p : q, b = p < q ? q : p;
  size_t j = (hash_ul ((unsigned long) a) ^ (hash_ul ((unsigned long) b) * 31))
    & (t->cap - 1);
  while (t->eh[j].idx1 != 0 && (t->eh[j].a != a || t->eh[j].b != b))
    j = (j + 1) & (t->cap - 1);
  return j;
}

static long et_find (const EdgeTab * t, long p, long q)
{
  size_t j = et_slot (t, p, q);
  return t->eh[j].idx1 - 1;
}

static long et_add (EdgeTab * t, long p, long q)
{
  size_t j = et_slot (t, p, q);
  if (t->eh[j].idx1 == 0) {
    t->eh[j].a = p < q ? p : q;
    t->eh[j].b = p < q ? q : p;
    t->eh[j].idx1 = ++t->n;
    t->el[(t->n - 1) * 2 + 0] = p;
    t->el[(t->n - 1) * 2 + 1] = q;
  }
  return t->eh[j].idx1 - 1;
}

/* --- crossing constraint edges (in plan), swept along Easting */

typedef struct { double e0, e1; long ei; } Sweep;

static int sweep_cmp (const void * pa, const void * pb)
{
  const Sweep * a = (const Sweep *) pa;
  const Sweep * b = (const Sweep *) pb;
  if (a->e0 != b->e0)
    return a->e0 < b->e0 ? -1 : 1;
  return a->ei < b->ei ? -1 : (a->ei > b->ei ? 1 : 0);
}

/* > 0: c left of a->b, in x = E, y = N */
static double orient_en (const double * xyz, long a, long b, long c)
{
  const double * pa = xyz + a * 3;
  const double * pb = xyz + b * 3;
  const double * pc = xyz + c * 3;
  return (pb[1] - pa[1]) * (pc[0] - pa[0]) - (pb[0] - pa[0]) * (pc[1] - pa[1]);
}

static int opposite (double u, double v)
{
  return (u > 0.0 && v < 0.0) || (u < 0.0 && v > 0.0);
}

/* Counts pairs of constraint edges crossing away from a shared point;
 * prints the first few. Gives up (returns -1) above maxPairs tests. */
static long count_crossings (const double * xyz, const EdgeTab * t,
                             const int * econ, const Brk * brk,
                             const char * file)
{
  Sweep * sw;
  long n = 0, i, j, found = 0, tests = 0;
  const long maxPairs = 200000000L;

  sw = (Sweep *) malloc (((size_t) t->n + 1) * sizeof (Sweep));
  if (sw == NULL)
    return -1;
  for (i = 0; i < t->n; i++)
    if (econ[i]) {
      double e0 = xyz[t->el[i * 2] * 3 + 1], e1 = xyz[t->el[i * 2 + 1] * 3 + 1];
      sw[n].e0 = e0 < e1 ? e0 : e1;
      sw[n].e1 = e0 < e1 ? e1 : e0;
      sw[n].ei = i;
      n++;
    }
  qsort (sw, (size_t) n, sizeof (Sweep), sweep_cmp);
  for (i = 0; i < n; i++)
    for (j = i + 1; j < n && sw[j].e0 <= sw[i].e1; j++) {
      long a = t->el[sw[i].ei * 2], b = t->el[sw[i].ei * 2 + 1];
      long c = t->el[sw[j].ei * 2], d = t->el[sw[j].ei * 2 + 1];
      if (++tests > maxPairs) {
        free (sw);
        return -1;
      }
      if (a == c || a == d || b == c || b == d)
        continue;
      if (opposite (orient_en (xyz, a, b, c), orient_en (xyz, a, b, d))
          && opposite (orient_en (xyz, c, d, a), orient_en (xyz, c, d, b))) {
        if (found < 5) {
          const char * t1 = brk[econ[sw[i].ei] - 1].tag;
          const char * t2 = brk[econ[sw[j].ei] - 1].tag;
          fprintf (stderr, PROGRAM ": %s: breaklines %s and %s cross "
                   "without a shared point (near N %.3f E %.3f)\n", file,
                   t1[0] ? t1 : "(unnamed)", t2[0] ? t2 : "(unnamed)",
                   0.5 * (xyz[a * 3] + xyz[b * 3]),
                   0.5 * (xyz[a * 3 + 1] + xyz[b * 3 + 1]));
        }
        found++;
      }
    }
  free (sw);
  return found;
}

/*
 * Writes the buffered surface as a GTS file, with the breaklines as
 * constraint edges (use_brk). May append breakline points to s->xyz.
 * Returns 1 on success.
 */
static int sb_write_gts (SurfBuf * s, int use_brk, double tol,
                         const char * path, const char * file,
                         long * nv_out, long * ne_out, BrkStats * st)
{
  EdgeTab   et;
  long *    fe = NULL;      /* 3 edge numbers per face */
  long *    vnum = NULL;    /* point index -> GTS vertex number, 0 = unused */
  long *    bmap = NULL;    /* breakline point -> point index */
  int *     econ = NULL;    /* edge -> breakline + 1, 0 = plain edge */
  int *     euse = NULL;    /* edge -> number of faces */
  long *    adjs = NULL;    /* adjacency (CSR) of the face edges */
  long *    adj = NULL;
  long *    path_v = NULL;  /* vertices of a walk along a breakline */
  CellEnt * ce = NULL;
  long      nvused = 0, nvTin = s->nv, nbmax, maxE, f, k, i, b;
  long      pathcap = 0, faceEdges;
  size_t    ecap = 16;
  double    cell = tol > 0.0 ? tol : 1.0;
  FILE *    fp;
  char      b1[64], b2[64], b3[64];
  int       err, ok = 0, faceless = s->nf == 0;

  memset (st, 0, sizeof (*st));
  memset (&et, 0, sizeof (et));
  if (!use_brk)
    s->nbrk = 0;
  nbmax = use_brk ? s->nbp : 0;
  maxE = s->nf * 3 + nbmax + 1;
  while (ecap < (size_t) maxE * 2 + 16)
    ecap *= 2;

  /* room for every breakline point to be added as a new point */
  if (nbmax > 0 && s->nv + nbmax > s->capv) {
    double * np = (double *) realloc (s->xyz, (size_t) (s->nv + nbmax)
                                      * 3 * sizeof (double));
    if (np == NULL)
      goto oom;
    s->xyz = np;
    s->capv = s->nv + nbmax;
  }

  et.cap = ecap;
  et.eh = (EdgeEnt *) calloc (ecap, sizeof (EdgeEnt));
  et.el = (long *) malloc (((size_t) maxE * 2 + 2) * sizeof (long));
  fe = (long *) malloc (((size_t) s->nf * 3 + 1) * sizeof (long));
  econ = (int *) calloc ((size_t) maxE + 1, sizeof (int));
  euse = (int *) calloc ((size_t) maxE + 1, sizeof (int));
  bmap = (long *) malloc (((size_t) nbmax + 1) * sizeof (long));
  if (et.eh == NULL || et.el == NULL || fe == NULL || econ == NULL
      || euse == NULL || bmap == NULL)
    goto oom;

  /* ---- breakline points -> TIN points (or new points) */
  if (nbmax > 0) {
    long nnew = 0;
    double d;

    ce = (CellEnt *) malloc (((size_t) (nvTin > nbmax ? nvTin : nbmax) + 1)
                             * sizeof (CellEnt));
    if (ce == NULL)
      goto oom;
    for (k = 0; k < nvTin; k++) {
      ce[k].cx = floor (s->xyz[k * 3] / cell);
      ce[k].cy = floor (s->xyz[k * 3 + 1] / cell);
      ce[k].idx = k;
    }
    qsort (ce, (size_t) nvTin, sizeof (CellEnt), cell_cmp);
    for (i = 0; i < s->nbp; i++) {
      const double * p = s->bxyz + i * 3;
      bmap[i] = cell_match (ce, nvTin, s->xyz, cell, tol, p[0], p[1], &d);
      if (bmap[i] >= 0 && d > 0.0)
        st->snapped++;
    }
    /* proximity points and the dimension of each point */
    for (b = 0; b < s->nbrk; b++) {
      const Brk * br = s->brk + b;
      for (i = br->first; i < br->first + br->count; i++) {
        if (bmap[i] >= 0 && br->dim == 3) {
          double dz = fabs (s->bxyz[i * 3 + 2] - s->xyz[bmap[i] * 3 + 2]);
          if (dz > (tol > 0.0 ? tol : 0.0)) {
            st->zdiff++;
            if (dz > st->zdiffMax)
              st->zdiffMax = dz;
          }
        }
        if (br->proximity && bmap[i] < 0 && !faceless) {
          bmap[i] = -2;                       /* not added: no constraint */
          st->proxPts++;
        }
      }
    }
    /* points with no TIN point: added once, shared by breaklines that
     * meet there (a closed breakline, two breaklines at one point) */
    for (i = 0; i < s->nbp; i++)
      if (bmap[i] == -1) {
        ce[nnew].cx = floor (s->bxyz[i * 3] / cell);
        ce[nnew].cy = floor (s->bxyz[i * 3 + 1] / cell);
        ce[nnew].idx = i;
        nnew++;
      }
    qsort (ce, (size_t) nnew, sizeof (CellEnt), cell_cmp);
    for (i = 0; i < s->nbp; i++) {
      double cx, cy;
      int di, dj;
      if (bmap[i] != -1)
        continue;
      bmap[i] = s->nv;
      s->xyz[s->nv * 3 + 0] = s->bxyz[i * 3 + 0];
      s->xyz[s->nv * 3 + 1] = s->bxyz[i * 3 + 1];
      s->xyz[s->nv * 3 + 2] = s->bxyz[i * 3 + 2];
      s->nv++;
      st->added++;
      /* later breakline points at the same place use the same point */
      cx = floor (s->bxyz[i * 3] / cell);
      cy = floor (s->bxyz[i * 3 + 1] / cell);
      for (di = -1; di <= 1; di++)
        for (dj = -1; dj <= 1; dj++) {
          double kx = cx + di, ky = cy + dj;
          long lo = 0, hi = nnew;
          while (lo < hi) {
            long mid = (lo + hi) / 2;
            if (ce[mid].cx < kx || (ce[mid].cx == kx && ce[mid].cy < ky))
              lo = mid + 1;
            else
              hi = mid;
          }
          for (; lo < nnew && ce[lo].cx == kx && ce[lo].cy == ky; lo++) {
            long j = ce[lo].idx;
            double dn = s->bxyz[j * 3] - s->bxyz[i * 3];
            double de = s->bxyz[j * 3 + 1] - s->bxyz[i * 3 + 1];
            if (bmap[j] == -1 && (tol > 0.0 ? sqrt (dn * dn + de * de) <= tol
                                              : (dn == 0.0 && de == 0.0)))
              bmap[j] = bmap[i];
          }
        }
    }
    free (ce);
    ce = NULL;
  }

  vnum = (long *) calloc ((size_t) s->nv + 1, sizeof (long));
  if (vnum == NULL)
    goto oom;

  /* ---- edges of the faces: each one once, in the order and direction
   * first met */
  for (f = 0; f < s->nf; f++)
    for (k = 0; k < 3; k++) {
      long p = s->tri[f * 3 + k];
      long q = s->tri[f * 3 + (k + 1) % 3];
      long e = et_add (&et, p, q);
      fe[f * 3 + k] = e + 1;
      euse[e]++;
    }
  faceEdges = et.n;
  for (k = 0; k < faceEdges; k++)
    if (euse[k] > 2)
      st->nonManifold++;

  /* adjacency of the face edges, for walking along a breakline */
  adjs = (long *) calloc ((size_t) s->nv + 2, sizeof (long));
  adj = (long *) malloc (((size_t) faceEdges * 2 + 1) * sizeof (long));
  if (adjs == NULL || adj == NULL)
    goto oom;
  for (k = 0; k < faceEdges; k++) {
    adjs[et.el[k * 2] + 1]++;
    adjs[et.el[k * 2 + 1] + 1]++;
  }
  for (k = 0; k < s->nv; k++)
    adjs[k + 1] += adjs[k];
  {
    long * fill = (long *) malloc (((size_t) s->nv + 1) * sizeof (long));
    if (fill == NULL)
      goto oom;
    memcpy (fill, adjs, (size_t) s->nv * sizeof (long));
    for (k = 0; k < faceEdges; k++) {
      long p = et.el[k * 2], q = et.el[k * 2 + 1];
      adj[fill[p]++] = q;
      adj[fill[q]++] = p;
    }
    free (fill);
  }

  /* ---- breakline segments -> constraint edges */
  for (b = 0; b < s->nbrk; b++) {
    const Brk * br = s->brk + b;
    if (br->count == 0)
      st->empty++;
    if (br->proximity)
      continue;
    for (i = br->first; i + 1 < br->first + br->count; i++) {
      long p = bmap[i], q = bmap[i + 1], cur, npath = 0, e, steps = 0;
      double dn, de, len, tcur = 0.0, ptol;
      if (p < 0 || q < 0 || p == q)
        continue;
      st->segs++;
      dn = s->xyz[q * 3] - s->xyz[p * 3];
      de = s->xyz[q * 3 + 1] - s->xyz[p * 3 + 1];
      len = sqrt (dn * dn + de * de);
      ptol = tol > 0.0 ? tol : 1e-9 * len;

      /* walk from p to q along face edges through points on the segment */
      if (pathcap < 64) {
        long * np = (long *) realloc (path_v, 64 * sizeof (long));
        if (np == NULL)
          goto oom;
        path_v = np;
        pathcap = 64;
      }
      path_v[npath++] = p;
      cur = p;
      while (cur != q && len > 0.0) {
        long best = -1;
        double bestt = len;
        if (et_find (&et, cur, q) >= 0 && et_find (&et, cur, q) < faceEdges)
          best = q;
        else
          for (k = adjs[cur]; k < adjs[cur + 1]; k++) {
            long c = adj[k];
            double cn = s->xyz[c * 3] - s->xyz[p * 3];
            double cee = s->xyz[c * 3 + 1] - s->xyz[p * 3 + 1];
            double t = (cn * dn + cee * de) / len;
            double perp = fabs (cn * de - cee * dn) / len;
            if (perp <= ptol && t > tcur + 1e-12 * len && t < bestt) {
              best = c;
              bestt = t;
            }
          }
        if (best < 0 || ++steps > s->nv)
          break;
        if (npath >= pathcap) {
          long * np = (long *) realloc (path_v, (size_t) pathcap * 2
                                        * sizeof (long));
          if (np == NULL)
            goto oom;
          path_v = np;
          pathcap *= 2;
        }
        path_v[npath++] = best;
        cur = best;
        tcur = best == q ? len : bestt;
      }

      if (cur == q) {                         /* on TIN edges */
        if (npath > 2)
          st->walked++;
        for (k = 0; k + 1 < npath; k++) {
          e = et_find (&et, path_v[k], path_v[k + 1]);
          if (econ[e]) {
            st->shared++;
            continue;
          }
          econ[e] = (int) b + 1;
          et.el[e * 2] = path_v[k];          /* breakline direction */
          et.el[e * 2 + 1] = path_v[k + 1];
          st->marked++;
        }
      }
      else {                                  /* an extra edge */
        e = et_find (&et, p, q);
        if (e >= 0 && econ[e]) {
          st->shared++;
          continue;
        }
        if (e < 0)
          e = et_add (&et, p, q);
        econ[e] = (int) b + 1;
        et.el[e * 2] = p;
        et.el[e * 2 + 1] = q;
        st->extra++;
      }
    }
  }

  /* ---- vertices: the points used by a face or a constraint (all points
   * of a surface without faces), in the order of the file; added points
   * last */
  for (k = 0; k < s->nf * 3; k++)
    vnum[s->tri[k]] = 1;
  for (k = faceEdges; k < et.n; k++) {
    vnum[et.el[k * 2]] = 1;
    vnum[et.el[k * 2 + 1]] = 1;
  }
  if (faceless)
    for (k = 0; k < s->nv; k++)
      vnum[k] = 1;
  for (k = 0; k < s->nv; k++)
    if (vnum[k])
      vnum[k] = ++nvused;

  if (s->nbrk > 0 && et.n > 0) {
    st->crossings = count_crossings (s->xyz, &et, econ, s->brk, file);
    if (st->crossings < 0) {
      st->crossings = 0;
      st->crossSkipped = 1;
    }
  }

  fp = fopen (path, "w");
  if (fp == NULL) {
    fprintf (stderr, PROGRAM ": cannot create %s\n", path);
    goto done;
  }
  fprintf (fp, "%ld %ld %ld\n", nvused, et.n, s->nf);
  for (k = 0; k < s->nv; k++)
    if (vnum[k])
      fprintf (fp, "%s %s %s\n",
               fmt_num (s->xyz[k * 3 + 1], b1),     /* x = Easting  */
               fmt_num (s->xyz[k * 3 + 0], b2),     /* y = Northing */
               fmt_num (s->xyz[k * 3 + 2], b3));    /* z            */
  for (k = 0; k < et.n; k++) {
    fprintf (fp, "%ld %ld", vnum[et.el[k * 2]], vnum[et.el[k * 2 + 1]]);
    if (econ[k] && !faceless) {               /* faceless: 'delaunay' input */
      const char * tag = s->brk[econ[k] - 1].tag;
      if (tag[0])
        fprintf (fp, " C:%s", tag);
      else
        fprintf (fp, " C");
    }
    fputc ('\n', fp);
  }
  for (f = 0; f < s->nf; f++)
    fprintf (fp, "%ld %ld %ld\n", fe[f * 3], fe[f * 3 + 1], fe[f * 3 + 2]);
  err = ferror (fp);
  if (fclose (fp) != 0)
    err = 1;
  if (err) {
    fprintf (stderr, PROGRAM ": write error on %s\n", path);
    goto done;
  }
  *nv_out = nvused;
  *ne_out = et.n;
  ok = 1;
  goto done;

oom:
  fprintf (stderr, PROGRAM ": out of memory writing %s\n", path);
done:
  free (et.eh); free (et.el); free (fe); free (vnum); free (bmap);
  free (econ); free (euse); free (adjs); free (adj); free (path_v); free (ce);
  return ok;
}

/* ====================================================================
 * LandXML handler
 * ==================================================================== */

typedef struct {
  /* element stack (local names) */
  char    stack[MAX_DEPTH][NAME_LEN];
  int     depth;

  /* character data of the current element */
  char *  text;
  size_t  tn, tcap;

  /* options */
  char    prefix[PATH_LEN];
  int     keep_invisible;
  int     keep_order;
  int     verbose;
  int     no_breaklines;
  double  tol;

  /* header, printed with -v */
  char    lxVersion[NAME_LEN];
  char    project[STR_LEN];
  char    appName[STR_LEN], appVer[NAME_LEN];
  char    unitSys[16], linUnit[NAME_LEN];
  char    csName[STR_LEN], csEpsg[NAME_LEN];

  /* current surface */
  int     inSurf;
  int     nSurf;
  char    surfName[STR_LEN];
  char    surfFile[NAME_LEN + 16];
  char    pId[NAME_LEN];
  int     fInvis;
  long    sPts, sFaces;
  double  zmin, zmax;
  SurfBuf sb;
  NameSet names;

  /* totals */
  int     nWritten, nSkipped;

  int     err;
} Ctx;

static const char * parent_of (const Ctx * x)
{
  return x->depth >= 2 ? x->stack[x->depth - 2] : "";
}

static void end_surface (Ctx * x)
{
  SurfBuf * s = &x->sb;
  char path[PATH_LEN + NAME_LEN + 32];
  char b1[64], b2[64];
  long nv = 0, ne = 0;
  int b, constraints = 0;
  BrkStats st;

  sprintf (path, "%s%s.gts", x->prefix, x->surfFile);
  if (!x->no_breaklines)
    for (b = 0; b < s->nbrk; b++)
      if (!s->brk[b].proximity && s->brk[b].count > 1)
        constraints = 1;

  if (x->verbose) {
    printf ("Surface %d: \"%s\"  points=%ld  faces=%ld", x->nSurf,
            x->surfName, x->sPts, x->sFaces);
    if (x->sPts > 0)
      printf ("  z=[%s .. %s]", fmt_num (x->zmin, b1),
              fmt_num (x->zmax, b2));
    if (s->nbrk > 0)
      printf ("  breaklines=%d%s", s->nbrk,
              x->no_breaklines ? " (ignored: -b)" : "");
    printf ("\n");
  }

  if (s->badRef)
    fprintf (stderr, PROGRAM ": %s: %ld face(s) use unknown point ids, "
             "skipped\n", x->surfFile, s->badRef);
  if (s->degen)
    fprintf (stderr, PROGRAM ": %s: %ld degenerate face(s) skipped\n",
             x->surfFile, s->degen);
  if (s->badId)
    fprintf (stderr, PROGRAM ": %s: %ld point(s) without a numeric id "
             "skipped\n", x->surfFile, s->badId);
  if (s->dupId)
    fprintf (stderr, PROGRAM ": %s: %ld duplicate point id(s), the last "
             "one used\n", x->surfFile, s->dupId);
  if (s->brkOdd && !x->no_breaklines)
    fprintf (stderr, PROGRAM ": %s: %ld breakline point list(s) end with "
             "an incomplete point, ignored\n", x->surfFile, s->brkOdd);

  if (s->oom) {
    fprintf (stderr, PROGRAM ": out of memory reading surface \"%s\"; "
             "%s not written\n", x->surfName, path);
    x->err = 1;
    x->nSkipped++;
  }
  else if (s->nf == 0 && !constraints) {
    fprintf (stderr, PROGRAM ": surface \"%s\" has no faces; "
             "%s not written\n", x->surfName, path);
    x->nSkipped++;
  }
  else {
    if (!x->keep_order)
      sb_orient_up (s);
    if (sb_write_gts (s, !x->no_breaklines, x->tol, path, x->surfFile,
                      &nv, &ne, &st)) {
      printf ("%s: %ld vertices, %ld edges, %ld faces", path, nv, ne,
              s->nf);
      if (st.marked + st.extra > 0)
        printf (", %ld constraint edges", st.marked + st.extra);
      printf ("\n");
      x->nWritten++;
      if (s->nf == 0)
        printf ("  no faces: written as GTS 'delaunay' input (points and "
                "breakline edges, every edge a constraint)\n");
      if (x->verbose) {
        if (s->invis)
          printf ("  %ld invisible face(s) left out (-i keeps them)\n",
                  s->invis);
        if (s->flipped)
          printf ("  %ld face(s) turned to face up\n", s->flipped);
        if (st.segs > 0)
          printf ("  %ld breakline segment(s): %ld TIN edge(s) marked C, "
                  "%ld segment(s) along several TIN edges\n",
                  st.segs, st.marked, st.walked);
        if (st.snapped)
          printf ("  %ld breakline point(s) matched a TIN point within "
                  "the tolerance\n", st.snapped);
        if (st.shared)
          printf ("  %ld segment(s) on edges already marked by another "
                  "breakline\n", st.shared);
        if (st.proxPts)
          printf ("  %ld proximity breakline point(s) off the TIN "
                  "ignored\n", st.proxPts);
      }
      if (st.added)
        fprintf (stderr, PROGRAM ": %s: %ld breakline point(s) are not TIN "
                 "points: added as vertices\n", x->surfFile, st.added);
      if (st.extra && s->nf > 0)
        fprintf (stderr, PROGRAM ": %s: %ld breakline segment(s) do not "
                 "follow TIN edges: written as constraint edges outside "
                 "the faces (re-triangulate to honour them)\n",
                 x->surfFile, st.extra);
      if (st.zdiff)
        fprintf (stderr, PROGRAM ": %s: %ld breakline point(s) differ in "
                 "elevation from their TIN point (up to %s); the TIN "
                 "elevation is kept\n", x->surfFile, st.zdiff,
                 fmt_num (st.zdiffMax, b1));
      if (st.crossings)
        fprintf (stderr, PROGRAM ": %s: %ld pair(s) of breakline edges "
                 "cross without a shared point\n", x->surfFile,
                 st.crossings);
      if (st.crossSkipped)
        fprintf (stderr, PROGRAM ": %s: too many breakline edges to check "
                 "for crossings\n", x->surfFile);
      if (st.nonManifold)
        fprintf (stderr, PROGRAM ": %s: %ld edge(s) are used by more than "
                 "two faces (overlapping faces)\n", x->surfFile,
                 st.nonManifold);
      if (st.empty)
        fprintf (stderr, PROGRAM ": %s: %ld breakline(s) without points\n",
                 x->surfFile, st.empty);
    }
    else {
      x->err = 1;
      x->nSkipped++;
    }
  }
  sb_reset (s);
}

static int on_start (void * ud, const char * qname, const char ** attrs)
{
  Ctx * x = (Ctx *) ud;
  const char * name = xml_local_name (qname);
  const char * par;

  x->tn = 0;
  if (x->text)
    x->text[0] = '\0';
  if (x->depth >= MAX_DEPTH) {
    fprintf (stderr, PROGRAM ": elements nested too deeply\n");
    return 1;
  }
  copy_str (x->stack[x->depth++], name, NAME_LEN);
  par = parent_of (x);

  if (strcmp (name, "LandXML") == 0)
    copy_str (x->lxVersion, xml_attr (attrs, "version"),
              sizeof (x->lxVersion));
  else if (strcmp (name, "Project") == 0)
    copy_str (x->project, xml_attr (attrs, "name"), sizeof (x->project));
  else if (strcmp (name, "Application") == 0) {
    copy_str (x->appName, xml_attr (attrs, "name"), sizeof (x->appName));
    copy_str (x->appVer, xml_attr (attrs, "version"), sizeof (x->appVer));
  }
  else if ((strcmp (name, "Metric") == 0 || strcmp (name, "Imperial") == 0)
           && strcmp (par, "Units") == 0) {
    copy_str (x->unitSys, name, sizeof (x->unitSys));
    copy_str (x->linUnit, xml_attr (attrs, "linearUnit"),
              sizeof (x->linUnit));
  }
  else if (strcmp (name, "CoordinateSystem") == 0) {
    copy_str (x->csName, xml_attr (attrs, "name"), sizeof (x->csName));
    copy_str (x->csEpsg, xml_attr (attrs, "epsgCode"), sizeof (x->csEpsg));
  }
  else if (strcmp (name, "Surface") == 0) {
    char fallback[24];
    x->nSurf++;
    copy_str (x->surfName, xml_attr (attrs, "name"), sizeof (x->surfName));
    sprintf (fallback, "surface%d", x->nSurf);
    make_file_base (&x->names, x->surfName, fallback, x->surfFile);
    x->sPts = x->sFaces = 0;
    x->zmin = 1e300;
    x->zmax = -1e300;
    x->inSurf = 1;
    sb_reset (&x->sb);
  }
  else if (strcmp (name, "Breakline") == 0 && strcmp (par, "Breaklines") == 0
           && x->inSurf)
    sb_begin_breakline (&x->sb, xml_attr (attrs, "name"),
                        xml_attr (attrs, "brkType"));
  else if (strcmp (name, "P") == 0 && strcmp (par, "Pnts") == 0)
    copy_str (x->pId, xml_attr (attrs, "id"), sizeof (x->pId));
  else if (strcmp (name, "F") == 0 && strcmp (par, "Faces") == 0) {
    const char * i = xml_attr (attrs, "i");
    x->fInvis = (i != NULL && strcmp (i, "1") == 0);
  }
  return x->err;
}

static int on_text (void * ud, const char * s, size_t n)
{
  Ctx * x = (Ctx *) ud;
  if (x->tn + n + 1 > x->tcap) {
    size_t ncap = x->tcap ? x->tcap : 1024;
    char * np;
    while (ncap < x->tn + n + 1)
      ncap *= 2;
    np = (char *) realloc (x->text, ncap);
    if (np == NULL) {
      fprintf (stderr, PROGRAM ": out of memory\n");
      return 1;
    }
    x->text = np;
    x->tcap = ncap;
  }
  memcpy (x->text + x->tn, s, n);
  x->tn += n;
  x->text[x->tn] = '\0';
  return 0;
}

static int on_end (void * ud, const char * qname)
{
  Ctx * x = (Ctx *) ud;
  const char * name;
  const char * txt;
  double v[3];
  int n;

  (void) qname;
  if (x->depth <= 0)
    return 1;
  name = x->stack[x->depth - 1];
  txt = x->text ? x->text : "";

  /* only TIN points and faces inside a Surface are of interest */
  if (x->nSurf > 0 && strcmp (name, "P") == 0
      && strcmp (parent_of (x), "Pnts") == 0) {
    n = parse_doubles (txt, v, 3);
    x->sPts++;
    if (n >= 3) {
      if (v[2] < x->zmin) x->zmin = v[2];
      if (v[2] > x->zmax) x->zmax = v[2];
    }
    sb_add_point (&x->sb, x->pId, v, n);
  }
  else if (x->nSurf > 0 && strcmp (name, "F") == 0
           && strcmp (parent_of (x), "Faces") == 0) {
    n = parse_doubles (txt, v, 3);
    x->sFaces++;
    if (n == 3)
      sb_add_face (&x->sb, v, x->fInvis, x->keep_invisible);
    else
      x->sb.badRef++;
  }
  else if (x->inSurf && (strcmp (name, "PntList3D") == 0
                         || strcmp (name, "PntList2D") == 0)
           && strcmp (parent_of (x), "Breakline") == 0)
    sb_add_brk_points (&x->sb, txt, name[7] == '2' ? 2 : 3);
  else if (strcmp (name, "Breakline") == 0)
    x->sb.inBrk = 0;
  else if (strcmp (name, "Surface") == 0) {
    end_surface (x);
    x->inSurf = 0;
  }

  x->depth--;
  x->tn = 0;
  if (x->text)
    x->text[0] = '\0';
  return x->err;
}

/* ====================================================================
 * main
 * ==================================================================== */

static void usage (FILE * fp)
{
  fprintf (fp,
    "Usage: " PROGRAM " [OPTION]... [FILE.xml]\n"
    "Writes every TIN surface of a LandXML file (standard input if no\n"
    "FILE) to its own GTS file, named after the surface:\n"
    "\"Existing Ground\" -> Existing_Ground.gts.\n"
    "\n");
  fprintf (fp,
    "  -o PREFIX  --prefix=PREFIX  put PREFIX before every file name,\n"
    "                              e.g. out/ or job1_\n"
    "  -i         --invisible      keep invisible faces (i=\"1\")\n"
    "  -k         --keep-order     keep the vertex order of the LandXML\n"
    "                              faces (default: all faces face up)\n");
  fprintf (fp,
    "  -b         --no-breaklines  ignore breaklines (no constraint edges)\n"
    "  -e TOL     --tolerance=TOL  distance (in plan, file units) within\n"
    "                              which a breakline point matches a TIN\n"
    "                              point (default 0.001; 0: exact)\n"
    "  -v         --verbose        print the file header and surface\n"
    "                              statistics\n"
    "  -h         --help           display this help and exit\n"
    "\n");
  fprintf (fp,
    "GTS coordinates are x = Easting, y = Northing, z = Elevation.\n"
    "Breakline edges are written as constraints: \"v1 v2 C:<name>\".\n");
}

int main (int argc, char * argv[])
{
  Ctx * x;
  XmlHandler h;
  FILE * fp;
  const char * infile = NULL;
  char errmsg[160];
  long errline = 0;
  int c = 0, rc, status;

  x = (Ctx *) calloc (1, sizeof (Ctx));      /* large: not on the stack */
  if (x == NULL) {
    fprintf (stderr, PROGRAM ": out of memory\n");
    return 1;
  }
  x->tol = 0.001;

  while (c != EOF) {
#ifdef HAVE_GETOPT_LONG
    static struct option long_options[] = {
      {"prefix", required_argument, NULL, 'o'},
      {"invisible", no_argument, NULL, 'i'},
      {"keep-order", no_argument, NULL, 'k'},
      {"no-breaklines", no_argument, NULL, 'b'},
      {"tolerance", required_argument, NULL, 'e'},
      {"verbose", no_argument, NULL, 'v'},
      {"help", no_argument, NULL, 'h'},
      { NULL, 0, NULL, 0 }
    };
    int option_index = 0;
    switch ((c = getopt_long (argc, argv, "o:ikbe:vh",
                              long_options, &option_index))) {
#else /* not HAVE_GETOPT_LONG */
    switch ((c = getopt (argc, argv, "o:ikbe:vh"))) {
#endif /* not HAVE_GETOPT_LONG */
    case 'o': /* prefix */
      copy_str (x->prefix, optarg, sizeof (x->prefix));
      break;
    case 'i': /* invisible */
      x->keep_invisible = 1;
      break;
    case 'k': /* keep-order */
      x->keep_order = 1;
      break;
    case 'b': /* no-breaklines */
      x->no_breaklines = 1;
      break;
    case 'e': { /* tolerance */
      char * end;
      x->tol = strtod (optarg, &end);
      if (end == optarg || *end != '\0' || x->tol < 0.0) {
        fprintf (stderr, PROGRAM ": invalid tolerance `%s'\n", optarg);
        free (x);
        return 1;
      }
      break;
    }
    case 'v': /* verbose */
      x->verbose = 1;
      break;
    case 'h': /* help */
      usage (stdout);
      free (x);
      return 0;
    case '?': /* wrong options */
      fprintf (stderr, "Try `" PROGRAM " --help' for more information.\n");
      free (x);
      return 1;
    }
  }

  if (optind < argc - 1) {
    fprintf (stderr, PROGRAM ": only one input file can be given\n"
             "Try `" PROGRAM " --help' for more information.\n");
    free (x);
    return 1;
  }
  if (optind < argc && strcmp (argv[optind], "-") != 0) {
    infile = argv[optind];
    fp = fopen (infile, "rb");
    if (fp == NULL) {
      fprintf (stderr, PROGRAM ": cannot open %s\n", infile);
      free (x);
      return 1;
    }
  }
  else {
    infile = "stdin";
    fp = stdin;
  }

  h.on_start = on_start;
  h.on_end = on_end;
  h.on_text = on_text;
  h.ud = x;

  rc = xml_parse_file (fp, &h, &errline, errmsg, sizeof (errmsg));
  if (fp != stdin)
    fclose (fp);

  if (x->verbose) {
    printf ("\n");
    if (x->lxVersion[0]) printf ("LandXML version : %s\n", x->lxVersion);
    if (x->project[0])   printf ("Project         : %s\n", x->project);
    if (x->appName[0])   printf ("Application     : %s %s\n", x->appName,
                                 x->appVer);
    if (x->unitSys[0])   printf ("Units           : %s, %s\n", x->unitSys,
                                 x->linUnit);
    if (x->csName[0] || x->csEpsg[0])
      printf ("Coord system    : %s%s%s\n", x->csName,
              x->csEpsg[0] ? "  EPSG:" : "", x->csEpsg);
    printf ("Surfaces        : %d read, %d written\n", x->nSurf,
            x->nWritten);
  }

  status = 0;
  if (rc != XML_OK) {
    fprintf (stderr, PROGRAM ": %s:%ld: %s\n", infile, errline, errmsg);
    status = 1;
  }
  else if (x->nSurf == 0) {
    fprintf (stderr, PROGRAM ": %s: no surfaces found\n", infile);
    status = 1;
  }
  if (x->err)
    status = 1;

  sb_free (&x->sb);
  names_free (&x->names);
  free (x->text);
  free (x);
  return status;
}
