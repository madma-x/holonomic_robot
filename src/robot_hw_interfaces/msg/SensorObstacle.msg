uint8 OPPONENT=1
uint8 OBSTACLE=2
uint8 id
uint8 type
float32 x                 # m, map frame (disc centre: near side of the object)
float32 y
float32 r                 # m
bool seen                 # seen this cycle
float32 hold_s            # remaining hold time if not seen
