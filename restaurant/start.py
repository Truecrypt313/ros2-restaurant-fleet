from room import Scene, home, CENTRES, COLORS
from service import Service
import os,sys,subprocess as sp,tempfile,signal,time,contextlib,fcntl
from pathlib import Path
import yaml
from ament_index_python.packages import get_package_share_directory as share
import rclpy
from tf2_msgs.msg import TFMessage
from rosgraph_msgs.msg import Clock

test=sys.argv[1:]==['--check']
geo=Path('geofencing').resolve()
sim=Path(share('nav2_minimal_tb3_sim'))
nav=Path(share('nav2_bringup'))
out=Path(tempfile.mkdtemp(prefix='restaurant46-'))
print('Protokolle:',out)
os.environ['ROS_LOG_DIR']=str(out)
os.environ['GZ_SIM_RESOURCE_PATH']=os.pathsep.join([str(sim/'models'),str(sim.parent),os.getenv('GZ_SIM_RESOURCE_PATH','')])
read=lambda p:yaml.safe_load(p.read_text())
def write(name,obj):
    p=out/name
    p.write_text(yaml.safe_dump(obj,sort_keys=False))
    return p
def replace_once(s,a,b):
    if s.count(a)!=1: raise RuntimeError('Launch-Vorlage geändert: '+a)
    return s.replace(a,b)
robots={f'robot{i+1}':home(i)[0] for i in range(4)}
world=out/'restaurant.sdf'
sp.run(['xacro','-o',world,'headless:=False',sim/'worlds/tb3_sandbox.sdf.xacro'],check=True)
scene=Scene(world)
scene.build(world)
from room import paths
import xml.etree.ElementTree as ET
routes=out/'routes.txt'
marker=out/'motion.ready'
routes.write_text(''.join(' '.join(map(str,row))+'\n' for row in paths()))
doc=ET.parse(world)
plugin=ET.SubElement(doc.find('world'),'plugin',filename='libRestaurantMotion.so',name='restaurant::Motion')
ET.SubElement(plugin,'routes').text=str(routes)
ET.SubElement(plugin,'marker').text=str(marker)
doc.write(world,encoding='utf-8')
bridge=read(sim/'configs/turtlebot3_waffle_bridge.yaml')
assert sum(t['topic_name']=='/clock' for t in bridge)==1
write('bridge.yaml',[t for t in bridge if t['topic_name']!='/clock'])
# Nur temporäre Kopien der installierten Launch-Dateien anpassen.
spawn=replace_once((sim/'launch/spawn_tb3.launch.py').read_text(),"'turtlebot3_waffle_bridge.yaml'",repr(str(out/'bridge.yaml')))
tb=replace_once((nav/'launch/tb3_simulation_launch.py').read_text(),"'spawn_tb3.launch.py'",repr(str(out/'spawn_tb3.launch.py')))
for name,s in [('spawn_tb3.launch.py',spawn),('fleet_tb3.launch.py',tb)]:
    compile(s,name,'exec')
    (out/name).write_text(s)
mapfile=world.with_suffix('.yaml')
rviz=out/'restaurant.rviz'
rv=read(geo/'fleet.rviz')
vm=rv['Visualization Manager']
vm['Displays']=vm['Displays'][:5]
vm['Displays'][1]['Alpha']=.95
vm['Views']['Current'].update(Scale=27.,X=0.,Y=0.,Angle=0.)
fourth=yaml.safe_load(yaml.safe_dump(vm['Displays'][4]).replace('/robot3/','/robot4/'))
fourth['Color']='180; 62; 255'
vm['Displays'].append(fourth)
for i,d in enumerate(vm['Displays'][2:]):
    d['Name']=f'Robot {i+1}'
    d['Shaft Length']=.6
    d['Head Length']=.26
write('restaurant.rviz',rv)
from hall import highlight
for i,(r,x) in enumerate(robots.items()):
    model=highlight((sim/'urdf/gz_waffle.sdf.xacro').read_text(),i%3)
    if i==3:model=model.replace('.02 .22 1 1','.67 .06 1 1')
    (out/(r+'.sdf.xacro')).write_text(model)
    p=read(geo/'nav2_geofencing.yaml')
    for c in ('global_costmap','local_costmap'):
        v=p[c][c]['ros__parameters']
        v.pop('filters',None);v.pop('keepout_filter',None)
        v['inflation_layer'].update(inflation_radius=.66,cost_scaling_factor=3.)
    p['planner_server']['ros__parameters']['GridBased'].update(allow_unknown=False,tolerance=.18)
    p['bt_navigator']['ros__parameters']['odom_topic']='/'+r+'/odom'
    p['collision_monitor']['ros__parameters']['FootprintApproach']['footprint_topic']='/'+r+'/local_costmap/published_footprint'
    ctrl=p['controller_server']['ros__parameters']
    # DWB must not switch to final rotation before the goal checker accepts XY.
    ctrl['general_goal_checker']['xy_goal_tolerance']=.25
    ctrl['FollowPath']['xy_goal_tolerance']=.20
    local=p['local_costmap']['local_costmap']['ros__parameters']
    local.update(width=5,height=5,update_frequency=8.)
    monitor=p['collision_monitor']['ros__parameters']
    monitor['FootprintApproach'].update(time_before_collision=2.5,min_points=3)
    monitor['polygons'].append('FrontStop')
    monitor['FrontStop']=dict(type='polygon',action_type='stop',enabled=True,
        points='[[0.44, 0.26], [0.44, -0.26], [0.0, -0.26], [0.0, 0.26]]',
        min_points=3,visualize=False)
    ctrl['FollowPath'].update(max_vel_x=.22,max_speed_xy=.22)
    ctrl['progress_checker'].update(movement_time_allowance=18.,required_movement_radius=.3)
    p['amcl']['ros__parameters'].update(set_initial_pose=True,initial_pose=dict(x=x,y=home(i)[1],z=0.,yaw=0.))
    write(r+'.yaml',p)
def robot_args(r,x):
    return ['ros2','launch',out/'fleet_tb3.launch.py','namespace:='+r,'robot_name:='+r,
            'use_namespace:=True','use_sim_time:=True','use_rviz:=False','headless:=False',
            'use_simulator:=False','use_composition:=False','autostart:=True',
            'robot_sdf:='+str(out/(r+'.sdf.xacro')),'map:='+str(mapfile),'params_file:='+str(out/(r+'.yaml')),'x_pose:='+str(x),'y_pose:='+str(home(int(r[-1])-1)[1])]
if test:
    sp.run(robot_args('robot1',home(0)[0])+['--show-args'],stdout=sp.DEVNULL,check=True)
    from check import verify
    verify(scene,out)
    sys.exit()
lock=open(Path.home()/'.cache/restaurant46.lock','a')
fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
jobs={}
def start(name,*args):
    with (out/(name+'.log')).open('w') as log:
        jobs[name]=sp.Popen(args,stdout=log,stderr=sp.STDOUT,start_new_session=True)
def tick():
    for k,j in jobs.items():
        if k in ('gui','rviz') and j.poll() is not None: continue
        if j.poll() is not None: raise RuntimeError(k+' beendet: '+(out/(k+'.log')).read_text()[-600:])
    rclpy.spin_once(node,timeout_sec=.15)
def wait(cond,label,limit=60):
    end=time.monotonic()+limit
    while not cond():
        if time.monotonic()>end: raise RuntimeError('Zeitüberschreitung: '+label)
        tick()
def wait_managers(part):
    pending=set(robots)
    deadline=time.monotonic()+120
    while pending:
        for r in sorted(pending):
            log=(out/(r+'.log')).read_text(errors='replace')
            lines=[line for line in log.splitlines() if f'[{r}.lifecycle_manager_{part}]' in line]
            if any('Managed nodes are active' in line for line in lines):
                pending.remove(r)
                print(r,part,'aktiv')
            elif any('Failed to bring up' in line for line in lines):
                raise RuntimeError(f'{r} {part}: {lines[-1]} – siehe {out}/{r}.log')
        if pending and time.monotonic()>deadline:
            raise RuntimeError(f'{part} fehlt für {sorted(pending)} – Protokolle: {out}')
        if pending:tick()
rclpy.init()
node=rclpy.create_node('restaurant46_start')
tf=set()
from collections import deque
times=deque(maxlen=32)
def got_tf(msg,r):
    for t in msg.transforms:
        if t.header.frame_id=='map' and t.child_frame_id=='odom': tf.add(r)
def run():
    for _ in range(20): rclpy.spin_once(node,timeout_sec=.15)
    if node.count_publishers('/clock') or any(ns.startswith('/robot') for _,ns in node.get_node_names_and_namespaces()):
        raise RuntimeError('ROS-Domäne 46 bereits belegt.')
    if 'world/' in sp.check_output(['gz','service','-l'],text=True,timeout=10):
        raise RuntimeError('Gazebo-Welt läuft bereits.')
    node.create_subscription(Clock,'/clock',lambda m:times.append(m.clock.sec*10**9+m.clock.nanosec),10)
    for r in robots:
        node.create_subscription(TFMessage,f'/{r}/tf',lambda m,r=r:got_tf(m,r),100)
    print('Starte Gazebo und gemeinsame Uhr …')
    start('world','gz','sim','-r','-s',world)
    start('clock','ros2','run','ros_gz_bridge','parameter_bridge','/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock')
    wait(lambda:len(times)>2 and times[-1]>times[0],'Simulationsuhr')
    for r,x in robots.items():
        start(r,*robot_args(r,x))
        wait(lambda:node.count_publishers('/'+r+'/scan')>0,r+' Scan-Bridge')
    wait(lambda:all(node.count_publishers('/'+r+'/scan') for r in robots),'Scan-Bridges')
    start('rviz','rviz2','-d',rviz,'--ros-args','-p','use_sim_time:=true','-r','/tf:=/robot1/tf','-r','/tf_static:=/robot1/tf_static')
    wait(lambda:all(node.count_subscribers('/'+r+'/amcl_pose') for r in robots),'RViz-Posen')
    wait_managers('localization')
    wait(lambda:len(tf)==len(robots),'map → odom für alle Roboter')
    start('gui','gz','sim','-g')
    if node.count_publishers('/clock')!=1: raise RuntimeError('Uhr nicht eindeutig')
    wait_managers('navigation')
    service=Service(node,out)
    wait(lambda:all(c.server_is_ready() for c in service.clients),'Navigation')
    wait(lambda:marker.is_file() and marker.read_text().strip()=='9','Bewegung aller 9 Fußgänger',35)
    print('9 Fußgänger bewegen sich. Restaurant geöffnet. Strg+C beendet die Simulation.')
    while rclpy.ok():
        tick()
        if times:service.step(times[-1]*1e-9)
try: run()
except KeyboardInterrupt: pass
finally:
    for sig in (signal.SIGINT,signal.SIGTERM,signal.SIGKILL):
        for j in reversed(list(jobs.values())):
            with contextlib.suppress(ProcessLookupError): os.killpg(j.pid,sig)
        if not jobs: break
        time.sleep(3 if sig==signal.SIGINT else 0.6)
        for j in jobs.values(): j.poll()
    if rclpy.ok(): rclpy.shutdown()
