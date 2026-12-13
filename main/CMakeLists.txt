if(NOT CMAKE_SCRIPT_MODE_FILE)
    include(../models/assets.cmake)
endif()
idf_component_register(SRCS app.c radio.c radio_esp.c sampler.c decoder.c display.c history.c cpr.c storage.c observation.c tuning.c wifi_console.c "${assets}"
    INCLUDE_DIRS "."
    PRIV_REQUIRES driver esp_timer esp_psram spiffs json nvs_flash esp_wifi esp_netif esp_event lwip heap)
# The Wi-Fi console bridge copies every printed line to its TCP clients:
# --wrap sends printf and puts references through the wrappers in
# wifi_console.c instead of straight to the console.
target_link_options(${COMPONENT_LIB} INTERFACE "-Wl,--wrap=printf" "-Wl,--wrap=puts")
