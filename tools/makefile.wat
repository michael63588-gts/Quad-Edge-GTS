# makefile.wat -- Open Watcom v2 wmake makefile for the qegts tools programs
#
#   cd tools
#   wmake -f makefile.wat           build the programs into tools\ow
#   wmake -f makefile.wat clean     remove tools\ow
#
# Build the library first (src\makefile.wat, or the top-level makefile.wat).
# The programs of Makefile.am (bin_PROGRAMS); gtstemplate is a shell script
# and is not built. getopt comes from MSVC\GETOPT.C and MSVC\GETOPTL.C.
# landxml2gts uses neither GLib nor gts.lib, but is linked like the others.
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
	gts2dxf.exe gts2oogl.exe gts2stl.exe gts2xyz.exe &
	gtscheck.exe gtscompare.exe landxml2gts.exe stl2gts.exe


all: $(PROGRAMS) .SYMBOLIC
	@%null

check: all .SYMBOLIC
	@%null

gts2dxf.exe: gts2dxf.obj $(PROG_DEPS)
gts2oogl.exe: gts2oogl.obj $(PROG_DEPS)
gts2stl.exe: gts2stl.obj $(PROG_DEPS)
gts2xyz.exe: gts2xyz.obj $(PROG_DEPS)
gtscheck.exe: gtscheck.obj $(PROG_DEPS)
gtscompare.exe: gtscompare.obj $(PROG_DEPS)
landxml2gts.exe: landxml2gts.obj $(PROG_DEPS)
stl2gts.exe: stl2gts.obj $(PROG_DEPS)


getopt.obj: $(OW_ROOT)\MSVC\GETOPT.C .AUTODEPEND
	$(CC) $(GETOPT_CFLAGS) -fo=$^@ $(OW_ROOT)\MSVC\GETOPT.C

getoptl.obj: $(OW_ROOT)\MSVC\GETOPTL.C .AUTODEPEND
	$(CC) $(GETOPT_CFLAGS) -fo=$^@ $(OW_ROOT)\MSVC\GETOPTL.C

$(GTS_LIB):
	@echo $(GTS_LIB) not found: build the library first (wmake -f makefile.wat in src)
	@%abort

!endif

!include $(OW_ROOT)\watcom\rules.mif
