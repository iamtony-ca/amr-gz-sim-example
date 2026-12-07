"""정지 명령이 '도착'과 경합할 때 /nav_stop_complete 가 나가는가.

_move_result_callback 은 CANCELED 일 때만 통지를 보낸다.
정지를 걸었는데 goal 이 SUCCEEDED 로 끝나면 _stop_in_flight 만 조용히 내려가고
통지는 나가지 않는다(원본 코드 761-762행). fleet_decision 은 그걸 기다린다.
"""
import sys, time, rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, UInt8
from geometry_msgs.msg import Pose
from navigation_command_msgs.msg import NavigationCommand
from navigation_monitoring_msgs.msg import NavigationMonitoring

TRIES = int(sys.argv[1]) if len(sys.argv) > 1 else 8
FIRE_DIST = float(sys.argv[2]) if len(sys.argv) > 2 else 0.45

def pose(x,y):
    p=Pose(); p.position.x=x; p.position.y=y; p.orientation.w=1.0; return p

class P(Node):
    def __init__(self):
        super().__init__('probe_stop_vs_arrival')
        self.move_pub=self.create_publisher(NavigationCommand,'/move_command',10)
        self.stop_pub=self.create_publisher(UInt8,'/stop_command',10)
        self.main_stop=self.create_publisher(UInt8,'/main_stop_command',10)
        self.n=0; self.driving=False; self.dist=0.0; self.reached=False
        self.create_subscription(Bool,'/nav_stop_complete',
                                 lambda m: setattr(self,'n',self.n+1), 10)
        self.create_subscription(NavigationMonitoring,'/ros2_nav2_monitoring_data',self.mon,10)
    def mon(self,m):
        self.driving=m.ros_nav_driving; self.dist=m.ros_nav_distance_remaining
        self.reached=m.ros_nav_is_destination_reached
    def move(self,seq,x,y):
        m=NavigationCommand(); m.goal_cnt=1; m.cmd_seq_num=seq
        m.goal_poses=[pose(x,y)]; m.from_node_id=[1]; m.to_node_id=[2]
        self.move_pub.publish(m)
    def spin(self,s):
        t=time.time()
        while time.time()-t<s: rclpy.spin_once(self, timeout_sec=0.02)

rclpy.init(); p=P(); p.spin(2.0)
p.main_stop.publish(UInt8(data=0)); p.spin(6.0)

TARGETS=[(0.0,0.0),(-4.0,2.0)]
miss=0; hit=0; skipped=0
for i in range(TRIES):
    tx,ty = TARGETS[i%2]
    seq = 60+i
    p.move(seq, tx, ty)
    t=time.time(); started=False
    while time.time()-t<50:
        p.spin(0.05)
        if p.driving and p.dist>1.0: started=True; break
    if not started:
        skipped+=1; p.main_stop.publish(UInt8(data=0)); p.spin(5.0); continue
    # 목표 근처까지 기다렸다가 정지를 건다
    t=time.time(); fired=False
    before=p.n
    while time.time()-t<60:
        p.spin(0.02)
        if p.dist <= FIRE_DIST and p.driving:
            p.stop_pub.publish(UInt8(data=1)); fired=True; break
        if p.reached: break
    if not fired:
        skipped+=1; p.main_stop.publish(UInt8(data=0)); p.spin(4.0); continue
    p.spin(8.0)
    got = p.n - before
    if got >= 1: hit += 1
    else:
        miss += 1
        print(f'  [{i+1}] dist<={FIRE_DIST} 에서 정지 -> /nav_stop_complete 없음 '
              f'(reached={p.reached})')
    p.main_stop.publish(UInt8(data=0)); p.spin(4.0)

print(f'\n시도 {TRIES} / 통지 있음 {hit} / 통지 없음 {miss} / 판정불가 {skipped}')
print('통지 없음이 1건이라도 있으면 fleet_decision 이 그 시점에 영구 정지한다.')
sys.exit(1 if miss else 0)
