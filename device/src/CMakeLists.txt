if(CMAKE_SCRIPT_MODE_FILE)
  idf_component_register(REQUIRES I2Cbus MPU ESP-DSP)
else()
  file(GLOB_RECURSE app_sources "${CMAKE_CURRENT_LIST_DIR}/*.*")
  list(FILTER app_sources EXCLUDE REGEX "/main\\.device[12]\\.cpp$")

  if(APP_MAIN STREQUAL "device1")
    set(app_main_source "main.device1.cpp")
  elseif(APP_MAIN STREQUAL "device2")
    set(app_main_source "main.device2.cpp")
  else()
    message(FATAL_ERROR "Set APP_MAIN to device1 or device2 in the PlatformIO environment")
  endif()

  list(APPEND app_sources "${CMAKE_CURRENT_LIST_DIR}/${app_main_source}")

  idf_component_register(SRCS ${app_sources} REQUIRES I2Cbus MPU ESP-DSP)
endif()