# NRLMSISE-00 (C version by D. Brodowski, public domain). Upstream code, kept unmodified
# apart from the documented `double doy` patch; warnings are suppressed for this target.
# nrlmsise-00_test.c is deliberately not compiled; it only documents the official test inputs.
add_library(nrlmsise00 STATIC nrlmsise-00.c nrlmsise-00_data.c)
target_include_directories(nrlmsise00 PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
if(MSVC)
  target_compile_options(nrlmsise00 PRIVATE /W0)
else()
  target_compile_options(nrlmsise00 PRIVATE -w)
  target_link_libraries(nrlmsise00 PUBLIC m)
endif()
