# ESP-IDF component "vebus" (Victron VE.Bus / MK3 protocol).
#
# Use it in an ESP-IDF project:
#  - component manager (main/idf_component.yml):
#      dependencies:
#        vebus:
#          git: https://github.com/GitNik1/VEBus.git
#          version: v2.0.0
#  - or a local copy: a component directory named "vebus" whose CMakeLists.txt
#    includes this file (see Examples/idf/VEBusBasic/components/vebus).
#    ESP-IDF names a local component after its directory, so the repository
#    folder itself (VEBus) would become the component "VEBus".
#
# Arduino / PlatformIO ignore this file (they use library.properties / library.json).
# The platform code is in src/vebus_port.h: without ARDUINO it uses the native
# ESP-IDF UART, GPIO, esp_timer and esp_log APIs.

file(GLOB VEBUS_SOURCES "${CMAKE_CURRENT_LIST_DIR}/src/*.cpp")

# The public header vebus_port.h includes driver/uart.h, driver/gpio.h,
# esp_timer.h and the FreeRTOS headers -> public requirements.
# Since IDF 5.3 the drivers are split into esp_driver_* components; the legacy
# "driver" component still exists there, but pulls in all drivers.
if("${IDF_VERSION_MAJOR}.${IDF_VERSION_MINOR}" VERSION_GREATER_EQUAL "5.3")
    set(VEBUS_REQUIRES esp_driver_uart esp_driver_gpio esp_timer freertos log)
else()
    set(VEBUS_REQUIRES driver esp_timer freertos log)
endif()

idf_component_register(SRCS ${VEBUS_SOURCES}
                       INCLUDE_DIRS "${CMAKE_CURRENT_LIST_DIR}/src"
                       REQUIRES ${VEBUS_REQUIRES})
