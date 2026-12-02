# One planning group of the environment loaded on the planning server.
string name
string[] joint_names
float64[] lower_limits       # rad or m, same order as joint_names
float64[] upper_limits
# Base of the group's kinematics: the default working frame.
string base_link
# Tip links IK can solve for; the first one is the default TCP frame.
string[] tip_links
# Links that move with the group (its links and everything attached below them).
string[] active_links
# IK solvers (kinematics plugins) of the group; empty when it has no IK.
string[] ik_solvers
string default_ik_solver
NamedJointState[] named_states
