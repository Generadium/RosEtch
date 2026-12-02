execute_process(COMMAND "${CMAKE_COMMAND}"
  -S "${CONSUMER_SOURCE}" -B "${CONSUMER_BINARY}"
  "-Drosetch_rviz_DIR=${ROSETCH_PACKAGE_DIR}"
  RESULT_VARIABLE configured)
if(NOT configured EQUAL 0)
  message(FATAL_ERROR "Downstream consumer configuration failed: ${configured}")
endif()
execute_process(COMMAND "${CMAKE_COMMAND}" --build "${CONSUMER_BINARY}" --parallel 2
  RESULT_VARIABLE built)
if(NOT built EQUAL 0)
  message(FATAL_ERROR "Downstream consumer build failed: ${built}")
endif()
