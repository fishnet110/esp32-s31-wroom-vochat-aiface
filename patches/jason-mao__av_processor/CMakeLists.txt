idf_component_register(
    INCLUDE_DIRS "include" "./"
    PRIV_INCLUDE_DIRS "private_include"
    SRC_DIRS "./src"
    # Local fix: av_processor 0.5.8 uses esp-sr (av_processor_type.h ->
    # esp_afe_config.h) and gmf_ai_audio (audio_processor.c -> esp_gmf_afe.h)
    # but never declares either dependency, so the compile fails.
    REQUIRES espressif__esp-sr
    PRIV_REQUIRES espressif__gmf_ai_audio
)
