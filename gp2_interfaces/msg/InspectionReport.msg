# GP2 Patrol
uint8 RESULT_CLEAR = 0
uint8 RESULT_BLOCKED = 1
uint8 RESULT_DOOR_OPEN = 2
uint8 RESULT_DOOR_CLOSED = 3
uint8 RESULT_NOT_REACHED = 4

std_msgs/Header header

uint32 checkpoint_id
uint32 result
float32 range_m
DetectedObject[] objects