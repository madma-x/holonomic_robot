uint8 UNSEEN=0
uint8 EMPTY=1
uint8 PENDING=2
uint8 BOX_1=3
uint8 BOX_2=4
uint8 BOX_3=5
uint8 PICKED=6
uint8 index               # spec spot index
string name               # our stack name, e.g. Y_hi_1
string label              # P1..P10
uint8 state
bool reappeared           # a box was confirmed after a PICKED command
float32 x                 # m, map frame (nominal until measured)
float32 y
float32 yaw               # rad, long side direction, 0..pi
float32 age_s             # since last actually seen, -1 = never / more than 25.4 s
