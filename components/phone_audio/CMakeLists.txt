idf_component_register(
    SRCS "phone_audio.c" "phone_audio_call_state.c" "phone_audio_volume.c"
         "phone_gap.c" "phone_a2dp.c" "phone_avrcp.c" "phone_hfp.c"
    INCLUDE_DIRS "include"
    REQUIRES audio bt
)
