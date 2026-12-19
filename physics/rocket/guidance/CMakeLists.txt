# The guidance (orbit, thrust integrals, PEG, guidance logic, pre-launch planner, baseline and
# product settings), shared by the 3DOF planner, the 6DOF flight and the product (sim/)
# (decision 0007; experiment and its documents: experiments/rocket/d4_guidance/).
add_library(fts_d4_guidance STATIC
  orbit.cpp thrust_integrals.cpp environment.cpp azimuth.cpp peg.cpp guidance.cpp planner.cpp
  guided_flight.cpp baseline.cpp)
target_include_directories(fts_d4_guidance PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_compile_features(fts_d4_guidance PUBLIC cxx_std_20)
target_link_libraries(fts_d4_guidance PUBLIC fts_d3_control)
if(MSVC)
  target_compile_options(fts_d4_guidance PRIVATE /W4 /utf-8)
else()
  target_compile_options(fts_d4_guidance PRIVATE -Wall -Wextra)
endif()
