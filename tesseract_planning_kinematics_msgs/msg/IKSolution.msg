# One IK solution, in the joint order of ComputeIK.Response.joint_names.
float64[] positions
bool within_limits
# true: a copy of another solution with joints shifted by a multiple of 2 pi.
bool redundant
# Index of the solver solution this one comes from (itself when not redundant).
uint32 source_index
# Collision result (only when the request asked for it).
bool in_collision
# m; smallest distance of contacts reported (contact_distance when none).
float64 min_distance
Contact[] contacts
