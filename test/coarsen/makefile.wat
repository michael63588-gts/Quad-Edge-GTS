# makefile.wat -- Open Watcom v2 wmake makefile for the coarsening tests
# (cartesian, c1, c2, c3, double_prism)
#
#   cd test\coarsen
#   wmake -f makefile.wat           build the programs into test\coarsen\ow
#   wmake -f makefile.wat check     build the tests
#   wmake -f makefile.wat clean     remove test\coarsen\ow
#
# Build the library first (src\makefile.wat, or the top-level makefile.wat).
# The test scripts flat.sh and flat1.sh need a Unix shell and are not run.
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

PROGRAMS = cartesian.exe c1.exe c2.exe c3.exe double_prism.exe

all: $(PROGRAMS) .SYMBOLIC
	@%null

check: all .SYMBOLIC
	@%null

cartesian.exe: cartesian.obj $(PROG_DEPS)
c1.exe: c1.obj $(PROG_DEPS)
c2.exe: c2.obj $(PROG_DEPS)
c3.exe: c3.obj $(PROG_DEPS)
double_prism.exe: double_prism.obj $(PROG_DEPS)

$(GTS_LIB):
	@echo $(GTS_LIB) not found: build the library first (wmake -f makefile.wat in src)
	@%abort

!endif

!include $(OW_ROOT)\watcom\rules.mif
