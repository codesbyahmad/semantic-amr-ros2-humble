# Snapshot of the semantic map published on /bot_1/semantic_map.

std_msgs/Header header
string map_id                   # Logical map identifier, e.g. "bot_1_semantic_map"
string detector                 # Active backend: "yolov8" or "mock"
mini_bot_interfaces/SemanticObject[] objects
