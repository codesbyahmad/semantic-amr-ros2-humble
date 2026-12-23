# A single semantic object observed by the perception pipeline and projected
# into the map frame. Produced by mini_bot_perception/semantic_mapper.

string id                       # Stable identifier, e.g. "chair_1"
string label                    # Detector class label, e.g. "chair"
float32 confidence              # Detector confidence in [0.0, 1.0]
geometry_msgs/Point position    # Object base position in the map frame (m)
float32 yaw_rad                 # Estimated yaw of the object in the map frame (rad)
geometry_msgs/Point bbox_center_px
float32 bbox_width_px
float32 bbox_height_px
string source                   # "yolov8" or "mock"
uint32 observations             # Number of merged observations
builtin_interfaces/Time last_seen
