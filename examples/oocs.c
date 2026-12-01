/* GTS - Library for the manipulation of triangulated surfaces
 * Copyright (C) 1999 Stéphane Popinet
 *
 * This library is free software; you can redistribute it and/or
 * modify it under the terms of the GNU Library General Public
 * License as published by the Free Software Foundation; either
 * version 2 of the License, or (at your option) any later version.
 *
 * This library is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.	 See the GNU
 * Library General Public License for more details.
 *
 * You should have received a copy of the GNU Library General Public
 * License along with this library; if not, write to the
 * Free Software Foundation, Inc., 59 Temple Place - Suite 330,
 * Boston, MA 02111-1307, USA.
 */

#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include <locale.h>
#include <math.h>
#include "gts.h"

/* oocs: out-of-core simplification (Lindstrom's method).
 *
 * Two input formats are read from the standard input:
 *
 *  - the default is a triangle list, read in one pass without keeping the
 *    surface in memory (hence "out of core"):
 *        <number of triangles>
 *        <xmin> <ymin> <zmin>
 *        <xmax> <ymax> <zmax>
 *        <x1> <y1> <z1> <x2> <y2> <z2> <x3> <y3> <z3>   (once per triangle)
 *
 *  - with -g, a GTS file, which is read into memory first.
 */

static void usage (FILE * fp)
{
  fprintf (fp,
	   "usage: oocs [-g] DELTA < infile > outfile\n"
	   "Simplifies a triangulated surface by vertex clustering.\n"
	   "DELTA is the cluster size, as a fraction of the diagonal of the\n"
	   "bounding box (0.05, say). The simplified surface is written to the\n"
	   "standard output as a GTS file.\n"
	   "\n"
	   "  -g   the input is a GTS file\n"
	   "       (default: a triangle list, see the comment in oocs.c:\n"
	   "        a triangle count, the two corners of the bounding box, and\n"
	   "        the nine coordinates of each triangle)\n");
}

static gint add_face (gpointer item, gpointer data)
{
  GtsTriangle * t = item;
  GtsVertex * v1, * v2, * v3;

  gts_triangle_vertices (t, &v1, &v2, &v3);
  gts_cluster_grid_add_triangle (data, GTS_POINT (v1), GTS_POINT (v2),
				 GTS_POINT (v3), NULL);
  return 0;
}

int main (int argc, char * argv[])
{
  GtsSurface * s;
  GtsBBox * bbox;
  gdouble delta;
  GtsPoint * p1, * p2, * p3;
  guint nt = 0, nread = 0;
  GtsRange cluster_stats;
  GtsClusterGrid * cluster_grid;
  gboolean gts_input = FALSE;
  char * end;
  double ratio;

  if (!setlocale (LC_ALL, "POSIX") && !setlocale (LC_ALL, "C"))
    g_warning ("cannot set locale to POSIX");

  if (argc == 3 && !strcmp (argv[1], "-g")) {
    gts_input = TRUE;
    argv[1] = argv[2];
    argc = 2;
  }
  if (argc != 2) {
    usage (stderr);
    return 1;
  }
  ratio = strtod (argv[1], &end);
  if (end == argv[1] || *end != '\0' || !(ratio > 0.)) {
    fprintf (stderr, "oocs: DELTA must be a positive number, not \"%s\"\n",
	     argv[1]);
    return 1;
  }

  s = gts_surface_new (gts_surface_class (),
		       gts_face_class (),
		       gts_edge_class (),
		       gts_vertex_class ());

  if (gts_input) {
    GtsSurface * in = gts_surface_new (gts_surface_class (),
				       gts_face_class (),
				       gts_edge_class (),
				       gts_vertex_class ());
    GtsFile * fp = gts_file_new (stdin);
    GtsBBox * b;

    if (gts_surface_read (in, fp)) {
      fprintf (stderr, "oocs: <stdin>:%d:%d: %s\n",
	       fp->line, fp->pos, fp->error);
      return 1;
    }
    gts_file_destroy (fp);
    nt = gts_surface_face_number (in);
    if (nt == 0) {
      fprintf (stderr, "oocs: the surface has no faces\n");
      return 1;
    }
    b = gts_bbox_surface (gts_bbox_class (), in);
    bbox = gts_bbox_new (gts_bbox_class (), s,
			 b->x1, b->y1, b->z1, b->x2, b->y2, b->z2);
    gts_object_destroy (GTS_OBJECT (b));
    delta = ratio*sqrt (gts_bbox_diagonal2 (bbox));
    if (!(delta > 0.)) {
      fprintf (stderr, "oocs: the bounding box of the surface is empty\n");
      return 1;
    }
    cluster_grid = gts_cluster_grid_new (gts_cluster_grid_class (),
					 gts_cluster_class (),
					 s, bbox, delta);
    gts_surface_foreach_face (in, add_face, cluster_grid);
    nread = nt;
    cluster_stats = gts_cluster_grid_update (cluster_grid);
    gts_object_destroy (GTS_OBJECT (in));
  }
  else {
    char line[256];
    unsigned a, b, c;

    bbox = gts_bbox_new (gts_bbox_class (), s, 0., 0., 0., 0., 0., 0.);
    if (!fgets (line, sizeof (line), stdin) ||
	sscanf (line, "%u", &nt) != 1 ||
	scanf ("%lf %lf %lf", &bbox->x1, &bbox->y1, &bbox->z1) != 3 ||
	scanf ("%lf %lf %lf", &bbox->x2, &bbox->y2, &bbox->z2) != 3) {
      fprintf (stderr,
	       "oocs: the input is not a triangle list (a triangle count and the\n"
	       "two corners of the bounding box were expected).\n"
	       "If it is a GTS file, use the -g option.\n");
      return 1;
    }
    if (sscanf (line, "%u %u %u", &a, &b, &c) == 3) {
      fprintf (stderr,
	       "oocs: the first line has three numbers: this looks like a GTS\n"
	       "file. Use the -g option to read one.\n");
      return 1;
    }
    delta = ratio*sqrt (gts_bbox_diagonal2 (bbox));
    if (!(delta > 0.)) {
      fprintf (stderr, "oocs: the bounding box in the input is empty\n");
      return 1;
    }

    cluster_grid = gts_cluster_grid_new (gts_cluster_grid_class (),
					 gts_cluster_class (),
					 s, bbox, delta);

    p1 = gts_point_new (gts_point_class (), 0., 0., 0.);
    p2 = gts_point_new (gts_point_class (), 0., 0., 0.);
    p3 = gts_point_new (gts_point_class (), 0., 0., 0.);

    while (scanf ("%lf %lf %lf", &p1->x, &p1->y, &p1->z) == 3 &&
	   scanf ("%lf %lf %lf", &p2->x, &p2->y, &p2->z) == 3 &&
	   scanf ("%lf %lf %lf", &p3->x, &p3->y, &p3->z) == 3) {
      gts_cluster_grid_add_triangle (cluster_grid, p1, p2, p3, NULL);
      nread++;
    }
    cluster_stats = gts_cluster_grid_update (cluster_grid);

    gts_object_destroy (GTS_OBJECT (p1));
    gts_object_destroy (GTS_OBJECT (p2));
    gts_object_destroy (GTS_OBJECT (p3));
    if (nread != nt)
      fprintf (stderr, "oocs: warning: %u triangles read, %u announced\n",
	       nread, nt);
  }
  gts_object_destroy (GTS_OBJECT (cluster_grid));

  fprintf (stderr, "Initial number of triangles: %u\n", nt);
  fprintf (stderr, "%d clusters of size: min: %g avg: %.1f|%.1f max: %g\n",
	   cluster_stats.n,
	   cluster_stats.min, 
	   cluster_stats.mean, cluster_stats.stddev, 
	   cluster_stats.max);
  gts_surface_print_stats (s, stderr);
  gts_surface_write (s, stdout);

  return 0;
}
