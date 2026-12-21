# 6 仅保留历史编号，绑扎改用 /binding/command，7 历史 Q3.1（无法中断运动），8/9 横移，10/11 纵移
# 12 纵移距离 mm，13 横移根数，14/15 纵移/横移速度 mm/s
uint8 cmd
float32 value
# 真机自动执行器逐条分配非零编号。0 保留给手动及仿真消息。
uint64 request_id
