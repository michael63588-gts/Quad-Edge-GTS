# makefile.wat -- Open Watcom v2 wmake makefile for the quad-edge, crust and
# terrain tests (qetest, crusttest, terraintest)
#
#   cd test\qedge
#   wmake -f makefile.wat           build the programs into test\qedge\ow
#   wmake -f makefile.wat check     build and run the tests
#   wmake -f makefile.wat clean     remove test\qedge\ow
#
# Build the library first (src\makefile.wat, or the top-level makefile.wat).
# "check" runs the three tests from test\qedge, as ctest does in the CMake
# build; qetest reads the surfaces of test\boolean\surfaces. (The Makefile in
# this directory is the GNU make one.)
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

PROGRAMS = qetest.exe crusttest.exe terraintest.exe

all: $(PROGRAMS) .SYMBOLIC
	@%null

# The tests need libglib-2.0-0.dll: one cmd.exe puts GLIB_BIN on its PATH and
# runs them (the internal SET of wmake does not reach the programs' DLL
# search). && stops at the first test that fails.
check: all .SYMBOLIC
	@cd ..
	cmd /c "set PATH=$(GLIB_BIN);$(%PATH)&& $(OW_OUT)\qetest.exe ..\boolean\surfaces && $(OW_OUT)\crusttest.exe && $(OW_OUT)\terraintest.exe"
	@cd $(OW_OUT)

qetest.exe: qetest.obj $(PROG_DEPS)
crusttest.exe: crusttest.obj $(PROG_DEPS)
terraintest.exe: terraintest.obj $(PROG_DEPS)

$(GTS_LIB):
	@echo $(GTS_LIB) not found: build the library first (wmake -f makefile.wat in src)
	@%abort

!endif

!include $(OW_ROOT)\watcom\rules.mif
