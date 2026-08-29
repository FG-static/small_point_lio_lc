# Transit state broadcast for the dual-form portal-crossing flow.
# This is a semantic event only: this stack never talks to the low-level
# controller. An external adapter node translates states into actuator
# commands and publishes the confirmed form back on /robot_form.
#
# STATE_WAITING_FORM_SWITCH is the "cannot pass as-is, waiting for form
# switch" broadcast; STATE_PASSED is the "portal crossed" broadcast;
# STATE_BLOCKED_FATAL means even the most permissive form cannot fit after
# close-range re-observation, so the mission layer must replan.
uint8 STATE_IDLE=0
uint8 STATE_APPROACHING=1
uint8 STATE_WAITING_FORM_SWITCH=2
uint8 STATE_FORM_READY=3
uint8 STATE_TRANSITING=4
uint8 STATE_PASSED=5
uint8 STATE_BLOCKED_FATAL=6

std_msgs/Header header
uint8 state
uint32 portal_id
uint32 region_id
# Latest min_clearance of the target region (meters).
float32 min_clearance
