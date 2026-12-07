// winros_bridge data_types.hpp 구조체 크기/오프셋 확인용 (test_protocols.py 가 g++ 로 컴파일해 실행)
#include <cstring>
#include <memory>
#include <map>
#include <cstddef>
#include "winros_bridge/data_types.hpp"
#include <cstdio>
int main(){
 printf("DrivingCmdData %zu DrivingGoalData %zu Pose2D %zu RosStatus %zu DockingCmdData %zu Jog %zu\n", sizeof(DrivingCmdData), sizeof(DrivingGoalData), sizeof(geometry_msgs::msg::Pose2D), sizeof(RosStatus), sizeof(DockingCmdData), sizeof(DrivingJogCmdData));
 printf("off goal_cnt %zu seq %zu data %zu ; goal from %zu to %zu pose %zu\n", offsetof(DrivingCmdData,goal_cnt), offsetof(DrivingCmdData,cmd_seq_num), offsetof(DrivingCmdData,data), offsetof(DrivingGoalData,from_node), offsetof(DrivingGoalData,to_node), offsetof(DrivingGoalData,goal_pose));
 RosStatus s; memset(&s,0,sizeof s);
 printf("ack_seq %td ack_code %td nav_seq %td dist %td cur_node %td err %td\n", (char*)&s.status.ros_cmd_ack_seq-(char*)&s, (char*)&s.status.ros_cmd_ack_code-(char*)&s, (char*)&s.status.ros_nav_cmd_seq_num-(char*)&s, (char*)&s.status.ros_nav_distance_remaining-(char*)&s, (char*)&s.status.ros_nav_current_node_id-(char*)&s, (char*)&s.status.ros_error_code-(char*)&s);
 s.status.ros_nav_acvtivation=1; s.status.ros_nav_driving=1; s.status.ros_nav_pause=1; s.status.ros_nav_is_destination_reached=1; printf("byte34=0x%02x\n", s.data[34]);
 memset(&s,0,sizeof s); s.status.ros_nav_driving_abort=1; printf("byte35=0x%02x\n", s.data[35]);
 memset(&s,0,sizeof s); s.status.auto_available=1; s.status.ok_state=1; printf("byte0=0x%02x\n", s.data[0]);
}
