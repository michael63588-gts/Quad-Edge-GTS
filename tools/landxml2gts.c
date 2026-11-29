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
 *
 * Everything else in the file (CgPoints, alignments, profiles, parcels...)
 * is read past and ignored.
 *
 * GTS files written
 * -----------------
 *   nVertices nEdges nFaces
 *   x y z        nVertices lines, x = Easting, y = Northing, z = Elevation
 *   v1 v2        nEdges lines, 1-based vertex numbers
 *   e1 e2 e3     nFaces lines, 1-based edge numbers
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
  double * xyz;         /* N, E, Z of each point, in file order */
  long     nv, capv;
  long *   tri;         /* 3 point indices (0-based) per face */
  long     nf, capf;
  IdEnt *  ids;
  size_t   idcap, idcount;
  long     badRef, badId, dupId, degen, invis, flipped;
  int      oom;
} SurfBuf;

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
}

static void sb_free (SurfBuf * s)
{
  free (s->xyz);
  free (s->tri);
  free (s->ids);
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

/* Writes the buffered surface as a GTS file. Returns 1 on success. */
static int sb_write_gts (const SurfBuf * s, const char * path,
                         long * nv_out, long * ne_out)
{
  typedef struct { long a, b, idx1; } EdgeEnt;
  EdgeEnt * eh;
  long *    fe;           /* 3 edge numbers per face */
  long *    el;           /* 2 vertex numbers per edge */
  long *    vnum;         /* point index -> GTS vertex number, 0 = unused */
  size_t    ecap = 16, j;
  long      ne = 0, nvused = 0, f, k;
  FILE *    fp;
  char      b1[64], b2[64], b3[64];
  int       err;

  while (ecap < (size_t) s->nf * 4 + 16)   /* more than the 3 per face */
    ecap *= 2;
  eh = (EdgeEnt *) calloc (ecap, sizeof (EdgeEnt));
  fe = (long *) malloc (((size_t) s->nf * 3 + 1) * sizeof (long));
  el = (long *) malloc (((size_t) s->nf * 6 + 2) * sizeof (long));
  vnum = (long *) calloc ((size_t) s->nv + 1, sizeof (long));
  if (eh == NULL || fe == NULL || el == NULL || vnum == NULL) {
    free (eh); free (fe); free (el); free (vnum);
    fprintf (stderr, PROGRAM ": out of memory writing %s\n", path);
    return 0;
  }

  /* vertices: the points used by a face, in the order of the file */
  for (k = 0; k < s->nf * 3; k++)
    vnum[s->tri[k]] = 1;
  for (k = 0; k < s->nv; k++)
    if (vnum[k])
      vnum[k] = ++nvused;

  /* edges: each one once, in the order and direction first met */
  for (f = 0; f < s->nf; f++)
    for (k = 0; k < 3; k++) {
      long p = s->tri[f * 3 + k];
      long q = s->tri[f * 3 + (k + 1) % 3];
      long a = p < q ? p : q, b = p < q ? q : p;
      j = (hash_ul ((unsigned long) a) ^ (hash_ul ((unsigned long) b) * 31))
        & (ecap - 1);
      while (eh[j].idx1 != 0 && (eh[j].a != a || eh[j].b != b))
        j = (j + 1) & (ecap - 1);
      if (eh[j].idx1 == 0) {
        eh[j].a = a;
        eh[j].b = b;
        eh[j].idx1 = ++ne;
        el[(ne - 1) * 2 + 0] = p;
        el[(ne - 1) * 2 + 1] = q;
      }
      fe[f * 3 + k] = eh[j].idx1;
    }

  fp = fopen (path, "w");
  if (fp == NULL) {
    fprintf (stderr, PROGRAM ": cannot create %s\n", path);
    free (eh); free (fe); free (el); free (vnum);
    return 0;
  }
  fprintf (fp, "%ld %ld %ld\n", nvused, ne, s->nf);
  for (k = 0; k < s->nv; k++)
    if (vnum[k])
      fprintf (fp, "%s %s %s\n",
               fmt_num (s->xyz[k * 3 + 1], b1),     /* x = Easting  */
               fmt_num (s->xyz[k * 3 + 0], b2),     /* y = Northing */
               fmt_num (s->xyz[k * 3 + 2], b3));    /* z            */
  for (k = 0; k < ne; k++)
    fprintf (fp, "%ld %ld\n", vnum[el[k * 2]], vnum[el[k * 2 + 1]]);
  for (f = 0; f < s->nf; f++)
    fprintf (fp, "%ld %ld %ld\n", fe[f * 3], fe[f * 3 + 1], fe[f * 3 + 2]);
  err = ferror (fp);
  if (fclose (fp) != 0)
    err = 1;
  free (eh); free (fe); free (el); free (vnum);
  if (err) {
    fprintf (stderr, PROGRAM ": write error on %s\n", path);
    return 0;
  }
  *nv_out = nvused;
  *ne_out = ne;
  return 1;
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

  /* header, printed with -v */
  char    lxVersion[NAME_LEN];
  char    project[STR_LEN];
  char    appName[STR_LEN], appVer[NAME_LEN];
  char    unitSys[16], linUnit[NAME_LEN];
  char    csName[STR_LEN], csEpsg[NAME_LEN];

  /* current surface */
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

  sprintf (path, "%s%s.gts", x->prefix, x->surfFile);

  if (x->verbose) {
    printf ("Surface %d: \"%s\"  points=%ld  faces=%ld", x->nSurf,
            x->surfName, x->sPts, x->sFaces);
    if (x->sPts > 0)
      printf ("  z=[%s .. %s]", fmt_num (x->zmin, b1),
              fmt_num (x->zmax, b2));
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

  if (s->oom) {
    fprintf (stderr, PROGRAM ": out of memory reading surface \"%s\"; "
             "%s not written\n", x->surfName, path);
    x->err = 1;
    x->nSkipped++;
  }
  else if (s->nf == 0) {
    fprintf (stderr, PROGRAM ": surface \"%s\" has no faces; "
             "%s not written\n", x->surfName, path);
    x->nSkipped++;
  }
  else {
    if (!x->keep_order)
      sb_orient_up (s);
    if (sb_write_gts (s, path, &nv, &ne)) {
      printf ("%s: %ld vertices, %ld edges, %ld faces\n", path, nv, ne,
              s->nf);
      x->nWritten++;
      if (x->verbose) {
        if (s->invis)
          printf ("  %ld invisible face(s) left out (-i keeps them)\n",
                  s->invis);
        if (s->flipped)
          printf ("  %ld face(s) turned to face up\n", s->flipped);
      }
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
    sb_reset (&x->sb);
  }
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
  else if (strcmp (name, "Surface") == 0)
    end_surface (x);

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
    "                              faces (default: all faces face up)\n"
    "  -v         --verbose        print the file header and surface\n"
    "                              statistics\n"
    "  -h         --help           display this help and exit\n"
    "\n");
  fprintf (fp,
    "GTS coordinates are x = Easting, y = Northing, z = Elevation.\n");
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

  while (c != EOF) {
#ifdef HAVE_GETOPT_LONG
    static struct option long_options[] = {
      {"prefix", required_argument, NULL, 'o'},
      {"invisible", no_argument, NULL, 'i'},
      {"keep-order", no_argument, NULL, 'k'},
      {"verbose", no_argument, NULL, 'v'},
      {"help", no_argument, NULL, 'h'},
      { NULL, 0, NULL, 0 }
    };
    int option_index = 0;
    switch ((c = getopt_long (argc, argv, "o:ikvh",
                              long_options, &option_index))) {
#else /* not HAVE_GETOPT_LONG */
    switch ((c = getopt (argc, argv, "o:ikvh"))) {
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
