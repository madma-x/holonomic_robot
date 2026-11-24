#!/usr/bin/env python3
"""One avoidance test case (run inside table_sim_jazzy, sim + Nav2 up).

usage: avcase.py name gx gy duration "t0:wx:wy,t1:wx:wy,..." [pre=px:py] [-v]

  - /sim/reset + /sim/start, then (pre=) drive the opponent to (px, py) first,
  - send our NavigateToPose goal (gx, gy),
  - drive the opponent with WORLD-frame velocities: each phase starts at t
    (s after our goal) and holds until the next one (converted to its body
    frame from its heading),
  - print min edge gap (centre distance - 2 * circumradius 0.1553, i.e.
    conservative: <0 is not necessarily contact), contacts, Nav2 status,
    collision events and controller loop-rate warnings during the case.
  -v adds a 0.5 s trace of both robots.
Ends 1.5 s after the last phase once the goal is done, or at `duration`
(then the goal is canceled and reported as 'still running')."""
import sys, json, math, time, subprocess, rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from std_msgs.msg import String
from std_srvs.srv import Trigger
from geometry_msgs.msg import Twist
from nav2_msgs.action import NavigateToPose

name, gx, gy, dur = sys.argv[1], float(sys.argv[2]), float(sys.argv[3]), float(sys.argv[4])
phases = [tuple(map(float, p.split(':'))) for p in sys.argv[5].split(',')] if len(sys.argv) > 5 and sys.argv[5] else [(0, 0, 0)]
R_OUT = 0.1553
def warn_count():
    return int(subprocess.run("grep -c 'missed its desired rate' /tmp/sim.log", shell=True, capture_output=True, text=True).stdout.strip() or 0)
w0 = warn_count()
rclpy.init(); n = Node('avcase')
state = {}
n.create_subscription(String, '/sim/score', lambda m: state.__setitem__('s', json.loads(m.data)), 10)
pub = n.create_publisher(Twist, '/opponent/cmd_vel', 10)
def call(srv):
    c = n.create_client(Trigger, srv); c.wait_for_service(5)
    f = c.call_async(Trigger.Request()); rclpy.spin_until_future_complete(n, f, timeout_sec=5)
call('/sim/reset'); time.sleep(0.5); call('/sim/start'); time.sleep(1.0)
pre = [a for a in sys.argv if a.startswith('pre=')]
if pre:  # drive the opponent to a start point before our goal is sent
    px, py = map(float, pre[0][4:].split(':'))
    tl = time.time(); state.pop('s', None)
    while time.time() - tl < 15:
        rclpy.spin_once(n, timeout_sec=0.02)
        s = state.get('s')
        if not s: continue
        o = s['robots']['opp']; ex, ey = px - o['x'], py - o['y']; d = math.hypot(ex, ey)
        tw = Twist()
        if d < 0.01: pub.publish(tw); break
        v = min(0.6, 2.0 * d); wx, wy = ex / d * v, ey / d * v; th = math.radians(o['th_deg'])
        tw.linear.x = math.cos(th) * wx + math.sin(th) * wy; tw.linear.y = -math.sin(th) * wx + math.cos(th) * wy
        pub.publish(tw)
    print(f'pre-positioned opp at ({o["x"]:.2f},{o["y"]:.2f}) in {time.time()-tl:.1f}s', flush=True)
    for _ in range(20): pub.publish(Twist()); time.sleep(0.03)
ac = ActionClient(n, NavigateToPose, '/navigate_to_pose'); ac.wait_for_server(5)
g = NavigateToPose.Goal(); g.pose.header.frame_id = 'map'
g.pose.pose.position.x, g.pose.pose.position.y = gx, gy; g.pose.pose.orientation.w = 1.0
gf = ac.send_goal_async(g); rclpy.spin_until_future_complete(n, gf, timeout_sec=5)
res_f = gf.result().get_result_async() if gf.result() else None
t0 = time.time(); trace = []; min_gap = 9; min_t = None; last = 0; done_t = None; at = None
last_phase_t = max(p[0] for p in phases)
while time.time() - t0 < dur:
    rclpy.spin_once(n, timeout_sec=0.02)
    el = time.time() - t0
    s = state.get('s')
    wx = wy = 0.0
    for p in phases:
        if el >= p[0]: wx, wy = p[1], p[2]
    tw = Twist()
    if s:
        th = math.radians(s['robots']['opp']['th_deg'])
        tw.linear.x = math.cos(th) * wx + math.sin(th) * wy
        tw.linear.y = -math.sin(th) * wx + math.cos(th) * wy
    pub.publish(tw)
    if not s: continue
    u, o = s['robots']['us'], s['robots']['opp']
    gap = math.hypot(u['x']-o['x'], u['y']-o['y']) - 2*R_OUT
    if gap < min_gap: min_gap, min_t, at = gap, el, (u['x'], u['y'], o['x'], o['y'])
    if el - last >= 0.5:
        last = el; trace.append(f"{el:4.1f}s us({u['x']:.2f},{u['y']:.2f}) opp({o['x']:.2f},{o['y']:.2f}) gap {gap:.2f}")
    if res_f and res_f.done():
        done_t = done_t or el
        if el > last_phase_t + 1.5 and el > done_t + 1.0: break
for _ in range(10): pub.publish(Twist()); time.sleep(0.02)
s = state['s']; u = s['robots']['us']
st = res_f.result().status if res_f and res_f.done() else 'still running'
if res_f and not res_f.done(): gf.result().cancel_goal_async(); rclpy.spin_once(n, timeout_sec=0.3)
print(f"== {name}: goal ({gx},{gy}) phases {phases}")
if '-v' in sys.argv: print('\n'.join(trace))
print(f"min edge gap {min_gap:.3f} m at {min_t:.1f}s us({at[0]:.2f},{at[1]:.2f}) opp({at[2]:.2f},{at[3]:.2f})")
print(f"contacts us={u['contacts']} opp={s['robots']['opp']['contacts']}  nav={st} (4=ok,6=aborted) at {done_t if done_t is None else round(done_t,1)}s  final us({u['x']:.2f},{u['y']:.2f})")
print('collisions:', [e.strip() for e in s['events'] if 'collid' in e], ' loop-rate warnings:', warn_count() - w0)
n.destroy_node(); rclpy.shutdown()
