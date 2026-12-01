# Message definition for the arbitration system
# Changing this requires rebuilding ma_arbiter_msgs with colcon build, and
# remember to source the workspace afterwards.

uint8 LEVEL_HIGH = 0
uint8 LEVEL_MID  = 1
uint8 LEVEL_LOW  = 2

uint8 REASON_NONE        = 0
uint8 REASON_SLIP        = 1
uint8 REASON_ASR_LOW     = 2
uint8 REASON_SENSOR      = 3
uint8 REASON_OUT_OF_ODOM = 4
uint8 REASON_NEED_HUMAN  = 5

std_msgs/Header header

# current level / level of the previous frame
uint8 level
uint8 prev_level

# reason for the degradation (one of five)
uint8 reason

# arbitration verdict
bool allow_nav         # whether the navigation command may be executed
bool need_confirm      # mid level requires user confirmation
bool use_voice         # voice channel or non-voice channel
bool vibrate
bool buzzer
uint32 cmd_granularity # 3=full 2=single step 1=shortest 0=no speech

# raw metrics, needed for debugging and logging
float32 slip_prob
float32 asr_cfdc
float32 sensor_health
float32 fused_kappa

# whether a level change happened this frame
bool changed
