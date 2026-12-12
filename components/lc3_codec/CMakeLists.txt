# esp_lc3_codec.c is the production audio codec (mesh and loopback are LC3-only)
# and the vendor LC3 library is only pulled for esp32s31.
if(NOT IDF_TARGET STREQUAL "esp32s31")
    message(FATAL_ERROR "The LC3 audio codec requires IDF_TARGET=esp32s31")
endif()

idf_component_register(
    SRCS "esp_lc3_codec.c"
    INCLUDE_DIRS "include"
    REQUIRES esp_audio_codec esp_timer esp_system log
)
