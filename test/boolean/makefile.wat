# makefile.wat -- Open Watcom v2 wmake makefile for the boolean operation tests
# (boole, cubes, gtsset)
#
#   cd test\boolean
#   wmake -f makefile.wat           build the programs into test\boolean\ow
#   wmake -f makefile.wat check     build the tests
#   wmake -f makefile.wat clean     remove test\boolean\ow
#
# Build the library first (src\makefile.wat, or the top-level makefile.wat).
# set.c is built as gtsset.exe ("set" is a command of cmd.exe). The test
# script test.sh needs a Unix shell and is not run.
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

PROGRAMS = gtsset.exe boole.exe cubes.exe

all: $(PROGRAMS) .SYMBOLIC
	@%null

check: all .SYMBOLIC
	@%null

gtsset.exe: gtsset.obj $(PROG_DEPS)
boole.exe: boole.obj $(PROG_DEPS)
cubes.exe: cubes.obj $(PROG_DEPS)

gtsset.obj: ..\set.c .AUTODEPEND
	$(CC) $(CFLAGS) -fo=$^@ ..\set.c

$(GTS_LIB):
	@echo $(GTS_LIB) not found: build the library first (wmake -f makefile.wat in src)
	@%abort

!endif

!include $(OW_ROOT)\watcom\rules.mif
