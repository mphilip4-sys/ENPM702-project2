uint8 OUTCOME_REACHED=0
uint8 OUTCOME_OBSTACLE=1
uint8 OUTCOME_CANCELLED=2
uint8 OUTCOME_TIMED_OUT=3
uint8 OUTCOME_REJECTED=4

std_msgs/Header header
uint32 checkpoint_id
uint8 outcome
float32 final_distance_m