cmake_minimum_required(VERSION 3.22)
project(ublox_dgnss)

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)
find_package(ublox_ubx_msgs REQUIRED)
find_package(ublox_ubx_interfaces REQUIRED)
find_package(ublox_dgnss_node REQUIRED)
find_package(ublox_nav_sat_fix_hp_node REQUIRED)

install(
  DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

set(cfg_header "${ublox_dgnss_node_DIR}/../config/ubx_cfg_item_map.hpp")
set(generator "${CMAKE_CURRENT_SOURCE_DIR}/scripts/generate_toml_from_existing.py")
set(config_dir "${CMAKE_CURRENT_BINARY_DIR}/config")
set(config_files
  "${config_dir}/f9p_ubx_config.toml"
  "${config_dir}/f9r_ubx_config.toml"
  "${config_dir}/x20p_ubx_config.toml"
  "${config_dir}/x20d_ubx_config.toml"
)

add_custom_command(
  OUTPUT ${config_files}
  COMMAND Python3::Interpreter "${generator}" --input "${cfg_header}" --output-dir "${config_dir}"
  DEPENDS "${cfg_header}" "${generator}"
  COMMENT "Generating UBX device configuration files"
  VERBATIM
)
add_custom_target(generate_ubx_configs ALL DEPENDS ${config_files})

install(
  FILES ${config_files}
  DESTINATION share/${PROJECT_NAME}/config
)

ament_package()
