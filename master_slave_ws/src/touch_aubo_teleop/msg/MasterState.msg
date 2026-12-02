# 同一份采样的时间戳与主手参考系，当前固定使用 touch_base。
std_msgs/Header header
# 主手位置使用米；当前仅采集位置，orientation 为单位四元数占位值。
geometry_msgs/Pose pose
# 离合/使能键状态：按住才跟随，松开后可重新摆放主手。
bool clutch
# 设备采样、标定状态和位置数值全部有效时才为 true。
bool valid
