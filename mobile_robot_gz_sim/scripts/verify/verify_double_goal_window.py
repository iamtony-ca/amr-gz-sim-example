"""goal 을 보냈지만 아직 accept 되지 않은 창(실측 4 ms)에 새 move 가 들어오면?

그 창에서는 _goal_handle 이 None 이라 overlapped 로 잡히지 않는다.
두 goal 이 함께 나가고, 먼저 끝난 goal 의 result 콜백이 _goal_handle = None 을
써버리면 살아 있는 goal 의 핸들을 잃는다. 그 뒤 정지 명령은 아무 일도 하지 않는다.
"""
import sys, time, rclpy
from rclpy.node import Node
from std_msgs.msg import UInt8
from geometry_msgs.msg import Pose
from navigation_command_msgs.msg import NavigationCommand
from navigation_monitoring_msgs.msg import NavigationMonitoring

GAP = float(sys.argv[1]) if len(sys.argv) > 1 else 0.004

def pose(x, y):
    p = Pose(); p.position.x = x; p.position.y = y; p.orientation.w = 1.0
    return p

class P(Node):
    def __init__(self):
        super().__init__('probe_double_goal')
        self.move_pub = self.create_publisher(NavigationCommand, '/move_command', 10)
        self.main_stop = self.create_publisher(UInt8, '/main_stop_command', 10)
        self.driving=False; self.dist=0.0; self.seq=0
        self.create_subscription(NavigationMonitoring, '/ros2_nav2_monitoring_data',
                                 self.mon, 10)
    def mon(self,m):
        self.driving=m.ros_nav_driving; self.dist=m.ros_nav_distance_remaining
        self.seq=m.ros_nav_cmd_seq_num
    def move(self,seq,x,y):
        m=NavigationCommand(); m.goal_cnt=1; m.cmd_seq_num=seq
        m.goal_poses=[pose(x,y)]; m.from_node_id=[1]; m.to_node_id=[2]
        self.move_pub.publish(m)
    def spin(self,s):
        t=time.time()
        while time.time()-t<s: rclpy.spin_once(self, timeout_sec=0.02)

rclpy.init(); p=P(); p.spin(2.0)
p.main_stop.publish(UInt8(data=0)); p.spin(6.0)

# 먼저 P1 로 복귀해 거리 확보
p.move(210, 0.0, 0.0); p.spin(35.0)
p.main_stop.publish(UInt8(data=0)); p.spin(5.0)

print(f'gap={GAP*1000:.0f} ms 로 move 두 개를 연달아 발행')
p.move(51, -11.0, 2.0)      # P3
time.sleep(GAP)
p.move(52, -1.0, -5.0)      # P6
t=time.time()
while time.time()-t<45 and not (p.driving and p.dist>1.0): p.spin(0.2)
print(f'  주행 상태 driving={p.driving} dist={p.dist:.2f} seq={p.seq}')
if not p.driving:
    print('  주행 시작 안 함 - 판정 불가'); sys.exit(3)

p.spin(4.0)
d_before = p.dist
print('  >>> 관제 STOP(/main_stop_command) 발행')
p.main_stop.publish(UInt8(data=99))
p.spin(8.0)
print(f'  정지 후 driving={p.driving} dist={p.dist:.2f} seq={p.seq}')
moved = abs(d_before - p.dist)
p.spin(6.0)
moved2 = abs(d_before - p.dist)
print(f'  STOP 이후 8초/14초 누적 거리변화 {moved:.2f} / {moved2:.2f} m')
ok = (not p.driving) and moved2 < 0.5
print(f'  -> {"OK: 정지함" if ok else "문제: STOP 이 먹지 않음 (핸들 유실)"}')
p.main_stop.publish(UInt8(data=0)); p.spin(4.0)
sys.exit(0 if ok else 1)
