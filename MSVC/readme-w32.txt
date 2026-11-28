readme-w32.txt - October 12, 2023

This distribution of GTS-0.7.6_6 was compiled on Visual Studio 2022 by Michael Loehr.

The files GTS-0.7.*  were compiled against GLib-2.28.8 .

The binaries may be compiled against directly without re-compiling either GLib or GTS.



The GLib binaries, libs, and includes are from the file:

		glib-dev_2.28.8-1_win32.zip

	The zip file contains compiled files and the source code and was downloaded at:

		https://download.gnome.org/binaries/win32/glib/


The directories included in this distribution should be installed as follows:


	Install the contents of these directories in the include directory of your compiler:
	
	C:\Program Files\Microsoft Visual Studio\2022\Community\VC\Tools\MSVC\14.35.32215\lib\x86

		glib-2.0\inc\*.*  i.e. Drive:\Program Files\Microsoft Visual Studio\2022\Community\VC\Tools\MSVC\14.35.32215\include\glib-2.0\*.*
		gts-0.7.6_6\inc\*.*	i.e. Drive:\Program Files\Microsoft Visual Studio\2022\Community\VC\Tools\MSVC\14.35.32215\include\gts-0.7.6_6\*.*
				

	Install the contents of these directories in the lib directory of your compiler:

		glib-2.0\lib  	i.e. Drive:\Program Files\Microsoft Visual Studio\2022\Community\VC\Tools\MSVC\14.35.32215\lib\x86\g*.lib
		gts-0.7.6_6\lib i.e. Drive:\Program Files\Microsoft Visual Studio\2022\Community\VC\Tools\MSVC\14.35.32215\lib\x86\gts*.lib

