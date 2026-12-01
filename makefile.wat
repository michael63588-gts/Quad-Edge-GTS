# makefile.wat -- Open Watcom v2 wmake makefile for qegts
#
#   wmake -f makefile.wat               library, examples,tools, and tests
#   wmake -f makefile.wat lib           src\ow\gts.lib only
#   wmake -f makefile.wat examples      library and examples
#   wmake -f makefile.wat tests         library and test programs
#   wmake -f makefile.wat tools         library and tool programs
#   wmake -f makefile.wat check         library and tests, then run the
#                                       quad-edge, crust and terrain tests
#   wmake -f makefile.wat clean         remove every ow\ output directory
#   wmake -f makefile.wat rebuild       clean, then build everything
#
# Options, for example GLIB_PREFIX=D:\glib-dev_2.28.8-1_win32 or DEBUG=1, are
# handed down to every directory. See README.watcom.

OW_TOP = .
!include $(OW_TOP)\watcom\watcom.mif

all: lib examples tools tests .SYMBOLIC
	@%null

lib: .SYMBOLIC
	cd src
	wmake -h -f makefile.wat $(OW_FWD) all
	cd ..

examples: lib .SYMBOLIC
	cd examples
	wmake -h -f makefile.wat $(OW_FWD) all
	cd ..

tools: lib .SYMBOLIC
	cd tools
	wmake -h -f makefile.wat $(OW_FWD) all
	cd ..

tests: lib .SYMBOLIC
	cd test
	wmake -h -f makefile.wat $(OW_FWD) all
	cd ..

check: lib .SYMBOLIC
	cd test
	wmake -h -f makefile.wat $(OW_FWD) check
	cd ..

clean: .SYMBOLIC
	cd src
	wmake -h -f makefile.wat $(OW_FWD) clean
	cd ..
	cd examples
	wmake -h -f makefile.wat $(OW_FWD) clean
	cd ..
	cd test
	wmake -h -f makefile.wat $(OW_FWD) clean
	cd ..
	cd tools
	wmake -h -f makefile.wat $(OW_FWD) clean
	cd ..

# everything from scratch
rebuild: clean all .SYMBOLIC
	@%null
