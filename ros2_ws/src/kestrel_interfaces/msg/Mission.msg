# A warehouse mission: an ordered list of steps with a priority.

string id                # unique, e.g. "M-2026-12-03-0007"
string name              # human-readable, e.g. "Pick B3 -> Dock A"
uint8 PRIORITY_LOW = 0
uint8 PRIORITY_NORMAL = 1
uint8 PRIORITY_HIGH = 2
uint8 priority
kestrel_interfaces/MissionStep[] steps
