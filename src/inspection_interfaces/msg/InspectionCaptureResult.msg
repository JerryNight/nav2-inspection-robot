# 一次巡检抓拍的结构化结果。

# header.frame_id 使用 map，stamp 记录结果生成时间。
std_msgs/Header header

string mission_id
string waypoint_name
uint32 waypoint_index

bool success
string message

# 证据文件和 JSON 元数据路径。
string raw_image_path
string annotated_image_path
string metadata_path

# 抓拍时的机器人地图位姿。
geometry_msgs/Point robot_position
geometry_msgs/Quaternion robot_orientation

# 本次抓拍检测到的所有红色目标。
InspectionTarget[] targets
