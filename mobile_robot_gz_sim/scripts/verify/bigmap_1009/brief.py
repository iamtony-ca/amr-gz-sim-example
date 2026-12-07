import json,sys
d=json.load(open(sys.argv[1]))
print('marks',d['marks_rel_s']); print('missed',d['missed_rate']); print('warn',{k:v for k,v in d['warn_counts'].items() if v})
print('host',d.get('host'),'avail_min',d.get('host_mem_avail_min_mb'),'rss_total',d['rss_total_ws_mb'],'laps',d.get('laps'), 'ALERT' if 'ALERT' in d else '')
print('clear',d.get('clear_wall_s'))
for k,v in d.get('plans',{}).items(): print(' plan',k,[(x['planning_time_s'],x['wall_s'],x['error_code'],x.get('error')) for x in v])
want=('planner_server','static_planner_server','path_validator_node','smoother_server','fleet_decision_node','controller_server','behavior_server','bt_navigator','map_server','filter_mask_server','docking_server','amcl','navigation_manager_node','winros_bridge_node')
for k in want:
    if k in d['procs']: print(' ',k,d['procs'][k])
import os, subprocess
D=os.path.dirname(sys.argv[1]); L=os.path.join(D,'r1.log')
if os.path.exists(L):
    def c(p): return subprocess.run(['grep','-c',p,L],capture_output=True,text=True).stdout.strip()
    print(f"clear req={c('clear entirely the global_costmap')} ok={c('Successfully cleared global')} to={c('Timed out clearing global')} costmap_to={c('Costmap timed out waiting')} bt_svc_to={c('Node timed out while executing serv')} HIT={c('StaticCollision] HIT')} W1drop={c('dropped update')}")
