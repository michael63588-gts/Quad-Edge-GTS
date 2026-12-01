# run_test.cmake -- CTest driver for tools/landxml2gts (see CMakeLists.txt)
#
#   cmake -DPROGRAM=<landxml2gts> -DGTSCHECK=<gtscheck> -DINPUT=<sample.xml>
#         -DEXPECTED=<dir> -DOUTPUT=<dir> -P run_test.cmake
#
# Converts INPUT into OUTPUT and checks that
#   - landxml2gts succeeds and warns about the surface without faces,
#   - it writes exactly the .gts files of EXPECTED, with the same contents
#     (line endings aside: the program writes text files),
#   - gtscheck reads every file and finds no incompatible faces (all faces
#     oriented the same way).

foreach(_var PROGRAM GTSCHECK INPUT EXPECTED OUTPUT)
  if(NOT DEFINED ${_var})
    message(FATAL_ERROR "run_test.cmake: ${_var} is not set")
  endif()
endforeach()

file(REMOVE_RECURSE "${OUTPUT}")
file(MAKE_DIRECTORY "${OUTPUT}")

execute_process(
  COMMAND "${PROGRAM}" -o "${OUTPUT}/" "${INPUT}"
  RESULT_VARIABLE _rc
  OUTPUT_VARIABLE _out
  ERROR_VARIABLE _err)
if(NOT _rc EQUAL 0)
  message(FATAL_ERROR "landxml2gts failed (${_rc}):\n${_out}${_err}")
endif()
if(NOT _err MATCHES "has no faces")
  message(FATAL_ERROR "missing warning about the surface without faces:\n${_err}")
endif()

file(GLOB _expected RELATIVE "${EXPECTED}" "${EXPECTED}/*.gts")
file(GLOB _written RELATIVE "${OUTPUT}" "${OUTPUT}/*.gts")
list(SORT _expected)
list(SORT _written)
if(NOT _expected STREQUAL _written)
  message(FATAL_ERROR "files written: ${_written}\nexpected: ${_expected}")
endif()

foreach(_file IN LISTS _expected)
  file(READ "${EXPECTED}/${_file}" _want)
  file(READ "${OUTPUT}/${_file}" _got)
  string(REPLACE "\r\n" "\n" _want "${_want}")
  string(REPLACE "\r\n" "\n" _got "${_got}")
  if(NOT _want STREQUAL _got)
    message(FATAL_ERROR "${_file} differs from ${EXPECTED}/${_file}:\n${_got}")
  endif()

  execute_process(
    COMMAND "${GTSCHECK}" -v
    INPUT_FILE "${OUTPUT}/${_file}"
    RESULT_VARIABLE _rc
    OUTPUT_VARIABLE _check
    ERROR_VARIABLE _check)
  if(NOT _check MATCHES "incompatible faces: 0")
    message(FATAL_ERROR "gtscheck on ${_file} (${_rc}):\n${_check}")
  endif()
endforeach()

list(LENGTH _expected _n)
message(STATUS "landxml2gts: ${_n} files as expected")
