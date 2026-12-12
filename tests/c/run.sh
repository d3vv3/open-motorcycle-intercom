#!/usr/bin/env bash
set -euo pipefail
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
flags=(-std=c11 -Wall -Wextra -Werror -pedantic)
if [[ $1 == sanitize ]]; then
    flags+=(-fsanitize=address,undefined -fno-sanitize-recover=all -g -O1)
fi

run() {
    local name=$1
    shift
    echo "$name"
    "$CC" "${flags[@]}" "$@" "tests/c/${name}_test.c" -o "$tmp/$name"
    "$tmp/$name"
}

"$CC" "${flags[@]}" -I. -fsyntax-only tests/c/wire_headers_compile.c
python3 tools/encode_notifications.py --output "$tmp/audio_prompts_data.c"
awk '/^static esp_err_t send_audio_packet\(/,/^}/' components/spi_bridge/bridge_tx.c > "$tmp/bridge_tx_enqueue.inc"
speex=(-Wno-sign-compare -DOUTSIDE_SPEEX -DFIXED_POINT -DRANDOM_PREFIX=omi_speex
       -Icomponents/speex_resampler components/speex_resampler/resample.c)
run speex_resampler -O2 "${speex[@]}" -lm
run speex_resampler -O2 -DRESAMPLE_FULL_SINC_TABLE "${speex[@]}" -lm
run mesh_core -I. -Ishared components/mesh/mesh_core.c
run cpu_profile_metrics -I.
run mesh_tx_slot -I.
run audio_bundle -I. shared/audio_bundle.c
run audio_packet_store -Icomponents/audio/include components/audio/audio_packet_store.c
run audio_pcm_resampler -Icomponents/audio/include components/audio/audio_pcm_resampler.c
run audio_prompt -Icomponents/audio/include components/audio/audio_prompt.c "$tmp/audio_prompts_data.c"
run audio_mesh_call -Icomponents/audio/include components/audio/audio_mesh_call.c
run audio_urgent -Icomponents/audio -Icomponents/audio/include components/audio/audio_prompt.c components/audio/audio_urgent.c components/audio/audio_mesh_call.c "$tmp/audio_prompts_data.c"
run audio_volume_mix -Icomponents/audio components/audio/audio_volume_mix.c
run audio_rate_converter -DAUDIO_RATE_CONVERTER_HOST_TEST -Icomponents/audio -Itests/c components/audio/audio_rate_converter.c "${speex[@]}" -lm
run audio_music_schedule -Icomponents/audio
run voice_cleanup -Icomponents/audio/include components/audio/voice_cleanup.c -lm
run audio_capture_fifo -Icomponents/audio components/audio/audio_capture_fifo.c
run audio_sample_fifo -Icomponents/audio components/audio/audio_sample_fifo.c components/audio/audio_route.c
run audio_route -Icomponents/audio/include -Icomponents/audio components/audio/audio_route.c
run phone_audio_call_state -Icomponents/phone_audio/include components/phone_audio/phone_audio_call_state.c
run phone_audio_volume -I. -Ishared -Imain -Icomponents/phone_audio/include components/phone_audio/phone_audio_volume.c
run call_policy -I. -Ishared -Imain -Icomponents/phone_audio/include -Icomponents/button/include
run phone_link_cue -Imain
run radio_policy -Imain
run button_gesture -Icomponents/button/include components/button/button_gesture.c
run hold_preview -I. -Ishared -Imain -Icomponents/button/include
run media_toggle_guard -Imain main/media_toggle_guard.c
run audio_playout_recovery -I. -Ishared -Icomponents/audio/include shared/audio_bundle.c shared/audio_tx_cache.c components/audio/audio_packet_store.c components/audio/audio_pcm_resampler.c components/audio/audio_mesh_call.c
run audio_rx_source_select -Icomponents/audio/include components/audio/audio_rx_source_select.c
run audio_tx_cache -I. shared/audio_tx_cache.c
run bridge_status_fresh -pthread -D_GNU_SOURCE -Itests/c/host_sdk -Icomponents/spi_bridge -Icomponents/spi_bridge/include -Icomponents/board/include -Ishared -I. components/spi_bridge/bridge_status.c
run bridge_tx_enqueue -I"$tmp"
run power_state -pthread -D_GNU_SOURCE -Itests/c/power_sdk -Itests/c/host_sdk -Icomponents/power/include components/power/power.c
run bridge_frame -I. shared/bridge_frame.c
run bridge_audio_capability -I.
run audio_rx_tracker -I. shared/audio_rx_tracker.c
run mesh_adaptive -I. -Ishared components/mesh/mesh_adaptive.c
run mesh_jitter_buffer -I. -Ishared
run mesh_wire -I.
run mesh_channel -I. -Ishared
run runtime_channel_control -I. -Ishared -Imain -Icomponents/button/include
