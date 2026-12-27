set(detector_sources "app_main.cpp" "inputs.cpp" "tracking_sender.cpp")
set(detector_includes ".")
# IDF scans requirements in a separate early pass without custom cache options.
# Keep these declarations unconditional; preview source/hooks stay opt-in and
# the linker removes unused networking code from the ordinary detector build.
set(detector_requires esp32-camera pedestrian_detect driver esp_timer esp_psram
    esp_wifi esp_netif esp_event nvs_flash lwip mbedtls esp_new_jpeg)
if(JARVIS_VPS_PREVIEW)
    list(APPEND detector_sources "../../prototypes/vps-preview/preview.cpp"
        "../../prototypes/vps-preview/transport.cpp")
    list(APPEND detector_includes "../../prototypes/vps-preview" "../../prototypes/vps-preview/generated")
endif()
idf_component_register(SRCS ${detector_sources} INCLUDE_DIRS ${detector_includes}
    REQUIRES ${detector_requires})
target_compile_features(${COMPONENT_LIB} PRIVATE cxx_std_17)
if(JARVIS_VPS_PREVIEW)
    target_compile_definitions(${COMPONENT_LIB} PRIVATE JARVIS_VPS_PREVIEW=1)
endif()
