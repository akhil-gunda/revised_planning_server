# One contact reported by Tesseract's checkTrajectory, with where along the trajectory it is.
uint32 step               # the segment from state step to step + 1 (DISCRETE: state step)
uint32 substep            # within the step (LVS checks)
uint32 substeps           # of the step
# The joint values (request joint_names order) the contact was found at: a discrete check tests
# state0; a continuous check sweeps from state0 to state1.
float64[] state0
float64[] state1
string[2] link_names
float64 distance          # m, negative = penetration
geometry_msgs/Point[2] nearest_points   # in the environment's root link
geometry_msgs/Vector3 normal
float64[2] cc_time        # continuous: where between state0 (0) and state1 (1); -1 otherwise
