# makefile.wat -- Open Watcom v2 wmake makefile for the qegts example programs
#
#   cd examples
#   wmake -f makefile.wat           build the programs into examples\ow
#   wmake -f makefile.wat clean     remove examples\ow
#
# Build the library first (src\makefile.wat, or the top-level makefile.wat).
# The programs of Makefile.am, plus contours and terrainrefine; set.c is built
# as gtsset.exe ("set" is a command of cmd.exe). happrox needs libnetpbm and
# is not built. getopt comes from MSVC\GETOPT.C and MSVC\GETOPTL.C.
# Options (GLIB_PREFIX=..., DEBUG=1): see README.watcom.

OW_TOP = ..
!ifdef OW_INNER
!include ..\$(OW_TOP)\watcom\watcom.mif
!else
!include $(OW_TOP)\watcom\watcom.mif
!endif

!ifdef OW_INNER

CFLAGS = $(OW_CFLAGS) -dHAVE_CONFIG_H -dGTS_OW_EXAMPLES $(OW_FORCE) &
	$(OW_PROG_INC) -i=$(OW_ROOT)\MSVC $(GLIB_INC) $(OW_SYSINC)

# GNU getopt: no forced include, it uses neither GLib nor qsort
GETOPT_CFLAGS = $(OW_CFLAGS) -dHAVE_CONFIG_H -i=$(OW_ROOT)\watcom &
	-i=$(OW_ROOT)\MSVC $(OW_SYSINC)

PROG_OBJS = getopt.obj getoptl.obj
PROG_LIBS = $(GTS_LIB) $(GLIB_LIBS)
PROG_DEPS = $(PROG_OBJS) $(GTS_LIB)

PROGRAMS = &
	transform.exe delaunay.exe gtsset.exe volume.exe cleanup.exe &
	coarsen.exe refine.exe iso.exe gtstoc.exe oocs.exe partition.exe &
	traverse.exe cartesian.exe split.exe smooth.exe sphere.exe &
	stripe.exe optimize.exe merge.exe contours.exe terrainrefine.exe

all: $(PROGRAMS) .SYMBOLIC
	@%null

check: all .SYMBOLIC
	@%null

transform.exe: transform.obj $(PROG_DEPS)
delaunay.exe: delaunay.obj $(PROG_DEPS)
gtsset.exe: gtsset.obj $(PROG_DEPS)
volume.exe: volume.obj $(PROG_DEPS)
cleanup.exe: cleanup.obj $(PROG_DEPS)
coarsen.exe: coarsen.obj $(PROG_DEPS)
refine.exe: refine.obj $(PROG_DEPS)
iso.exe: iso.obj $(PROG_DEPS)
gtstoc.exe: gtstoc.obj $(PROG_DEPS)
oocs.exe: oocs.obj $(PROG_DEPS)
partition.exe: partition.obj $(PROG_DEPS)
traverse.exe: traverse.obj $(PROG_DEPS)
cartesian.exe: cartesian.obj $(PROG_DEPS)
split.exe: split.obj $(PROG_DEPS)
smooth.exe: smooth.obj $(PROG_DEPS)
sphere.exe: sphere.obj $(PROG_DEPS)
stripe.exe: stripe.obj $(PROG_DEPS)
optimize.exe: optimize.obj $(PROG_DEPS)
merge.exe: merge.obj $(PROG_DEPS)
contours.exe: contours.obj $(PROG_DEPS)
terrainrefine.exe: terrainrefine.obj $(PROG_DEPS)

# set.c -> gtsset.exe (the gtsset.c copy left by the MSVC build is not used)
gtsset.obj: ..\set.c .AUTODEPEND
	$(CC) $(CFLAGS) -fo=$^@ ..\set.c

getopt.obj: $(OW_ROOT)\MSVC\GETOPT.C .AUTODEPEND
	$(CC) $(GETOPT_CFLAGS) -fo=$^@ $(OW_ROOT)\MSVC\GETOPT.C

getoptl.obj: $(OW_ROOT)\MSVC\GETOPTL.C .AUTODEPEND
	$(CC) $(GETOPT_CFLAGS) -fo=$^@ $(OW_ROOT)\MSVC\GETOPTL.C

$(GTS_LIB):
	@echo $(GTS_LIB) not found: build the library first (wmake -f makefile.wat in src)
	@%abort

!endif

!include $(OW_ROOT)\watcom\rules.mif
