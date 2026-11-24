# 로봇 상태 미러링 (hmi_bridge → Unity). /nonrt_state_data에서 고른 값 + 그리퍼 상태 캐시
builtin_interfaces/Time stamp

# TCP (base_link, 현재 tool_num 기준). cart_*_cur_pos
float64 tcp_x          # mm
float64 tcp_y
float64 tcp_z
float64 tcp_rx         # deg (cart_a_cur_pos)
float64 tcp_ry         # deg (cart_b_cur_pos)
float64 tcp_rz         # deg (cart_c_cur_pos)

float64[6] joint_torque  # j1~j6_cur_tor, 단위 [실측 필요]

uint8 robot_mode       # 0 = 자동, 1 = 수동 (2026-11-20 실측)
bool estop             # emg != 0
bool motion_done       # robot_motion_done == 1
uint8 tool_num
uint32 main_error_code
uint32 sub_error_code

# 그리퍼: /fr5/control/gripper_state 마지막 값. 한 번도 못 받았으면 GRIP_UNKNOWN, CMD_NONE, 0
uint8 grip_state       # GripperState 상수
uint8 grip_last_cmd    # GripperState 상수
float32 grip_pos       # %

# 그리퍼 원시값 (/nonrt_state_data). 의미 [실측 필요]
uint8 grip_motion_done
uint8 gripper_error        # grippererro
uint16 gripper_fault_num   # gripperfaultnum
