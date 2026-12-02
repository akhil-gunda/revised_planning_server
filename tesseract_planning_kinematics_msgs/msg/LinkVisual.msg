# One visual geometry of a link, to draw a ghost of the robot.
uint8 MESH=0
uint8 BOX=1
uint8 CYLINDER=2
uint8 SPHERE=3
string link_name
uint8 type
# Pose of the geometry in the link frame.
geometry_msgs/Pose origin
# MESH: absolute file path as the planning server resolved it.
string mesh_path
# MESH: scale; BOX: size x y z; CYLINDER: radius, length, 0; SPHERE: radius, 0, 0 (m)
float64[3] dimensions
