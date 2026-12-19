# Rocket ascent libraries (FTS_BUILD_EXPERIMENTS or FTS_BUILD_APP): the aerodynamic model
# (decision 0005), the 6DOF flight and attitude control (decision 0006) and the guidance
# (decision 0007). They were written as the experiments of plan 2 and moved here unchanged; the
# experiment programs that produced the decisions' results stay in experiments/rocket/ and link
# these libraries.
add_subdirectory(aero)
add_subdirectory(control)
add_subdirectory(guidance)
