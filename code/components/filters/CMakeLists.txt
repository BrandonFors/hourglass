set(srcs)
set(include_dirs ".")



list(APPEND srcs 
"comp_pitch_roll.c" 
"ext_kalman_pitch_roll.c" 
"low_pass.c"
) 



idf_component_register(SRCS "comp_pitch_roll.c" "${srcs}"
                       INCLUDE_DIRS "${include_dirs}"
                       PRIV_REQUIRES esp32_hal
                                     esp_timer) 
