# Runs PROGRAM and writes its standard output to OUTPUT.
#
# Used to generate predicates_init.h: a portable replacement for the shell
# redirection "./predicates_init > predicates_init.h" of the autotools build,
# which works with every generator and on every platform.
#
# Usage: cmake -DPROGRAM=<exe> -DOUTPUT=<file> -P run_to_file.cmake

if(NOT DEFINED PROGRAM OR NOT DEFINED OUTPUT)
  message(FATAL_ERROR "run_to_file.cmake: PROGRAM and OUTPUT must be defined")
endif()

execute_process(
  COMMAND "${PROGRAM}"
  OUTPUT_FILE "${OUTPUT}"
  RESULT_VARIABLE _result)

if(NOT _result EQUAL 0)
  file(REMOVE "${OUTPUT}")
  message(FATAL_ERROR "${PROGRAM} failed with status ${_result}")
endif()
