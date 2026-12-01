# One step of a warehouse mission. A mission is an ordered list of steps.

uint8 GOTO = 0           # drive to `target` station
uint8 DOCK = 1           # precision-dock at `target` (AprilTag)
uint8 UNDOCK = 2
uint8 VERIFY_ITEM = 3    # check with the camera that `expected_class` is present at the station
uint8 WAIT = 4           # wait `wait_s` seconds (e.g. loading)
uint8 type

string target            # station id from the station database, e.g. "shelf_B3", "dock_A"
string expected_class    # VERIFY_ITEM only, e.g. "box"
float32 wait_s           # WAIT only
