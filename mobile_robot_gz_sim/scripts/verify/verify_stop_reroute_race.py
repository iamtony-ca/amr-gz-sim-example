"""정지 취소가 진행 중(_stop_in_flight=True, _goal_handle!=None)일 때
새 move 가 들어오는 20 ms 창을 직접 노려 /nav_stop_complete 발행 여부를 본다.

[주의] 이 한 시험만 관제 UDP 경로가 아니라 /move_command 를 직접 발행한다.
창이 20 ms 라 winros_bridge 를 거쳐서는 재현할 수 없기 때문이다. 여기서 보려는 것은
관제 프로토콜이 아니라 navigation_manager 내부 분기의 도달 가능성이다.
"""
import sys, time, rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, UInt8
from geometry_msgs.msg import Pose
from navigation_command_msgs.msg import NavigationCommand
from navigation_monitoring_msgs.msg import NavigationMonitoring

GAP = float(sys.argv[1]) if len(sys.argv) > 1 else 0.004

def pose(x, y):
    p = Pose(); p.position.x = x; p.position.y = y; p.orientation.w = 1.0
    return p

class P(Node):
    def __init__(self):
        super().__init__('probe_stop_reroute_race')
        self.move_pub = self.create_publisher(NavigationCommand, '/move_command', 10)
        self.stop_pub = self.create_publisher(UInt8, '/stop_command', 10)
        self.main_stop_pub = self.create_publisher(UInt8, '/main_stop_command', 10)
        self.n = 0
        self.create_subscription(Bool, '/nav_stop_complete',
                                 lambda m: setattr(self, 'n', self.n + 1), 10)
        self.driving = False; self.dist = 0.0
        self.create_subscription(NavigationMonitoring, '/ros2_nav2_monitoring_data',
                                 self.mon, 10)
    def mon(self, m):
        self.driving = m.ros_nav_driving; self.dist = m.ros_nav_distance_remaining
    def move(self, seq, x, y):
        m = NavigationCommand()
        m.goal_cnt = 1; m.cmd_seq_num = seq
        m.goal_poses = [pose(x, y)]; m.from_node_id = [1]; m.to_node_id = [2]
        self.move_pub.publish(m)
    def spin(self, s):
        t = time.time()
        while time.time() - t < s: rclpy.spin_once(self, timeout_sec=0.02)

rclpy.init(); p = P(); p.spin(2.0)

p.main_stop_pub.publish(UInt8(data=0)); p.spin(6.0)
print(f'gap={GAP*1000:.0f} ms 로 시험')
p.move(41, -11.0, 2.0)                       # P3
t = time.time()
while time.time() - t < 45 and not (p.driving and p.dist > 2.0):
    p.spin(0.2)
if not p.driving:
    print('FATAL: 주행 시작 실패'); sys.exit(2)
print(f'  주행 중 dist={p.dist:.2f}')

before = p.n
p.stop_pub.publish(UInt8(data=1))            # 내부 정지
time.sleep(GAP)                              # 20 ms 창 안을 노린다
p.move(42, -4.0, 2.0)                        # 그 사이에 새 move
p.spin(15.0)
got = p.n - before
print(f'  -> /nav_stop_complete 수신 {got} 회  ({"OK" if got >= 1 else "누락 - fleet_decision 이 영구 정지"})')
p.main_stop_pub.publish(UInt8(data=0)); p.spin(4.0)
sys.exit(0 if got >= 1 else 1)
