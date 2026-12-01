# makefile.wat -- Open Watcom v2 wmake makefile for the qegts test programs
#
#   cd test
#   wmake -f makefile.wat           build the tests of boolean, coarsen,
#                                   delaunay and qedge (each into <dir>\ow)
#   wmake -f makefile.wat check     build them and run the qedge tests
#   wmake -f makefile.wat clean     remove the ow directories
#
# Build the library first (src\makefile.wat, or the top-level makefile.wat).
# Options (GLIB_PREFIX=..., DEBUG=1): see README.watcom.

OW_TOP = ..
!include $(OW_TOP)\watcom\watcom.mif

all: .SYMBOLIC
	cd boolean
	wmake -h -f makefile.wat $(OW_FWD) all
	cd ..
	cd coarsen
	wmake -h -f makefile.wat $(OW_FWD) all
	cd ..
	cd delaunay
	wmake -h -f makefile.wat $(OW_FWD) all
	cd ..
	cd qedge
	wmake -h -f makefile.wat $(OW_FWD) all
	cd ..

check: .SYMBOLIC
	cd boolean
	wmake -h -f makefile.wat $(OW_FWD) check
	cd ..
	cd coarsen
	wmake -h -f makefile.wat $(OW_FWD) check
	cd ..
	cd delaunay
	wmake -h -f makefile.wat $(OW_FWD) check
	cd ..
	cd qedge
	wmake -h -f makefile.wat $(OW_FWD) check
	cd ..

clean: .SYMBOLIC
	cd boolean
	wmake -h -f makefile.wat $(OW_FWD) clean
	cd ..
	cd coarsen
	wmake -h -f makefile.wat $(OW_FWD) clean
	cd ..
	cd delaunay
	wmake -h -f makefile.wat $(OW_FWD) clean
	cd ..
	cd qedge
	wmake -h -f makefile.wat $(OW_FWD) clean
	cd ..

# everything from scratch
rebuild: clean all .SYMBOLIC
	@%null
