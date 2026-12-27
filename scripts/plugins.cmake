# Add the native MuJoCo 4.2 plugin sources. Link their registration constructors
# directly into the WASM executable so the loader needs a single binary.
function(link_mujoco_plugins)
  if(NOT TARGET mujoco_wasm)
    message(FATAL_ERROR "Expected the MuJoCo WASM target")
  endif()
  # MJB stores plugin slots. Link registration constructors in the order
  # used by the installation that produced the binary files.
  set(sdf_sources
    plugin/sdf/sdf.cc
    plugin/sdf/bolt.cc
    plugin/sdf/bowl.cc
    plugin/sdf/gear.cc
    plugin/sdf/nut.cc
    plugin/sdf/torus.cc
    plugin/sdf/register.cc)
  set(actuator_sources plugin/actuator/pid.cc plugin/actuator/register.cc)
  set(sensor_sources plugin/sensor/touch_grid.cc plugin/sensor/register.cc)
  foreach(group IN LISTS MUJOCO_PLUGIN_ORDER)
    target_sources(mujoco_wasm PRIVATE ${${group}_sources})
  endforeach()
  # The optional peer provides the binding types for this engine version.
  get_target_property(flags mujoco_wasm LINK_FLAGS)
  string(REPLACE "--emit-tsd mujoco.d.ts" "" flags "${flags}")
  set_target_properties(mujoco_wasm PROPERTIES
    LINK_FLAGS "${flags}"
    RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/plugins")
endfunction()
cmake_language(DEFER CALL link_mujoco_plugins)
