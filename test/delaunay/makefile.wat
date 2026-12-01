# makefile.wat -- Open Watcom v2 wmake makefile for the Delaunay triangulation
# tests (cartesian, random)
#
#   cd test\delaunay
#   wmake -f makefile.wat           build the programs into test\delaunay\ow
#   wmake -f makefile.wat check     build the tests
#   wmake -f makefile.wat clean     remove test\delaunay\ow
#
# Build the library first (src\makefile.wat, or the top-level makefile.wat).
# The test scripts (cartesian.sh, ...) need a Unix shell and are not run.
# Options (GLIB_PREFIX=..., DEBUG=1): see README.watcom.

OW_TOP = ..\..
!ifdef OW_INNER
!include ..\$(OW_TOP)\watcom\watcom.mif
!else
!include $(OW_TOP)\watcom\watcom.mif
!endif

!ifdef OW_INNER

CFLAGS = $(OW_CFLAGS) -dHAVE_CONFIG_H $(OW_FORCE) $(OW_PROG_INC) &
	$(GLIB_INC) $(OW_SYSINC)

PROG_OBJS =
PROG_LIBS = $(GTS_LIB) $(GLIB_LIBS)
PROG_DEPS = $(GTS_LIB)

PROGRAMS = cartesian.exe random.exe

all: $(PROGRAMS) .SYMBOLIC
	@%null

check: all .SYMBOLIC
	@%null

cartesian.exe: cartesian.obj $(PROG_DEPS)
random.exe: random.obj $(PROG_DEPS)

$(GTS_LIB):
	@echo $(GTS_LIB) not found: build the library first (wmake -f makefile.wat in src)
	@%abort

!endif

!include $(OW_ROOT)\watcom\rules.mif
