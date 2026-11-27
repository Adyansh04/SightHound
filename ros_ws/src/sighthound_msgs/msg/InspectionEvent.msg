# One step of a ladder's inspection as it happens, for the protocol, the dashboard and the agent
# (/inspection/events).

std_msgs/Header header
# The ladder's id on /ladders ("L3").
string ladder_id
uint8 KIND_EVIDENCE=0
uint8 KIND_NOT_INSPECTED=1
# KIND_EVIDENCE: a view's frames were saved; KIND_NOT_INSPECTED: the ladder was logged without an
# inspection (message says why).
uint8 kind
# The saved frames ("L3-007"): <evidence_dir>/L3/007.jpg, each with a JSON sidecar beside it.
string[] evidence_ids
string evidence_dir
# Where and why: the station's index round the ladder, the posture ("look_up") and the purpose
# ("ring", "approach").
uint32 station
string posture
string purpose
# The label codes seen in these frames.
sighthound_msgs/CodeSighting[] codes
# What happened, for the operator.
string message
