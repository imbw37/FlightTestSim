# fts_orbit must fail fast (exit 1, Korean message) when --out is unwritable,
# without running the simulation. Args: EXE SCENARIO DATA BLOCKER
file(WRITE "${BLOCKER}" "not a directory\n")
string(TIMESTAMP t0 "%s")
execute_process(COMMAND "${EXE}" "${SCENARIO}" --out "${BLOCKER}/sub" --data "${DATA}"
  RESULT_VARIABLE rc OUTPUT_VARIABLE so ERROR_VARIABLE se)
string(TIMESTAMP t1 "%s")
math(EXPR dt "${t1} - ${t0}")
if(NOT rc EQUAL 1)
  message(FATAL_ERROR "expected exit code 1, got ${rc}\n${so}\n${se}")
endif()
if(dt GREATER 10)
  message(FATAL_ERROR "took ${dt} s: simulation ran before the output check")
endif()
if(NOT se MATCHES "오류")
  message(FATAL_ERROR "expected a Korean error message, got: ${se}")
endif()
