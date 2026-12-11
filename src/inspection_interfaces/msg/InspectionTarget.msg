# 一个红色目标在一次巡检抓拍中的结构化结果。

# 检测序号，从 1 开始。
int32 id

# LiDAR 融合状态：
# ok / no_valid_lidar_return / camera_to_lidar_tf_failed 等。
string status

# 是否成功得到 map 坐标系位置。
bool has_map_position

# 红色目标可见表面的地图位置。
geometry_msgs/Point map_position

# LiDAR 距离与角度。
float64 range_m
float64 camera_bearing_rad
float64 lidar_beam_angle_rad

# 图像检测结果。
float64 center_u
float64 center_v
float64 area_px
float64 fill_ratio
