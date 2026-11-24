# 경로 한 점. MoveTo.srv와 같은 의미 (직교 좌표, rx/ry는 control YAML 고정값)
uint8 MODE_J=1     # MoveTo.MODE_J와 같음
uint8 MODE_L=2     # MoveTo.MODE_L과 같음
float64 x          # mm, base_link, TCP 목표
float64 y
float64 z
float64 rz         # deg
uint8 mode         # 이 점으로 이동할 때의 방식. 이전 점 → 이 점
float32 speed      # % (1~100). 0이면 control 기본값
