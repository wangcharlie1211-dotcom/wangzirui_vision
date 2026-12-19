#!/usr/bin/env bash
# RC2027 方向 B｜只在本机的独立 Gazebo 仿真中测试视觉输出中断
set -eo pipefail
# 随工作空间重命名时优先使用脚本所在的工作空间。单独从共享目录运行时沿用原位置。
here="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
if [[ -f "$here/src/rc2027_exam/config/vision_dock.yaml" ]]; then
    cd "$here"
else
    cd "$HOME/wangzirui_vision"
fi
if pgrep -x gzserver >/dev/null; then
    echo '旧仿真仍在运行。请先在旧启动终端按 Ctrl+C，退出后再试。'
    exit 1
fi
source /opt/ros/humble/setup.bash
source install/local_setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=$((40 + RANDOM % 50))
export LIBGL_ALWAYS_SOFTWARE=1 OPENBLAS_NUM_THREADS=1 PYTHONUNBUFFERED=1
export GAZEBO_MASTER_URI="http://127.0.0.1:$((18000+ROS_DOMAIN_ID))"
mkdir -p runs
log="runs/stop_$(date +%Y%m%d_%H%M%S)_$$"
python3 - "$log" <<'PY' | tee "$log.txt"
import json, os, signal, subprocess, sys, time
from pathlib import Path
from time import monotonic as now
import rclpy
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from ament_index_python.packages import get_package_prefix

CMD = '/exam/drive_controller/cmd_vel_unstamped'
prefix = Path(get_package_prefix('rc2027_exam'))
if prefix.resolve() != (Path.cwd()/'install/rc2027_exam').resolve():
    raise SystemExit('Unexpected workspace: '+str(prefix))
exe = prefix/'lib/rc2027_exam'
params = prefix/'share/rc2027_exam/config/vision_dock.yaml'
log = sys.argv[1]
launched = []
commands, frames, states, odom = [], [], [], []
clock = [None]
events = {}
def record_clock(m):
    clock[0] = m.clock.sec + m.clock.nanosec * 1e-9

def on_cmd(m):
    commands.append((now(), clock[0], m.linear.x, m.angular.z))
def on_frame(m):
    frames.append((now(), clock[0], json.loads(m.data)['frame_count']))
def on_state(m):
    d = json.loads(m.data)
    states.append((now(),d['state'],d['error_msg']))
def on_odom(m):
    odom.append((now(),m.twist.twist.linear.x,m.twist.twist.angular.z))

def start(*args):
    p = subprocess.Popen(args, stdin=subprocess.DEVNULL, stdout=detail,
                         stderr=subprocess.STDOUT, start_new_session=True)
    launched.append(p)
    return p

def require(ok, message):
    if not ok:
        raise RuntimeError(message)

def wait_until(condition, timeout, label):
    until = now()+timeout
    while not condition():
        require(now()<until, 'Timeout: '+label+'; last state '+str(states[-1:]))
        for p in launched:
            require(p.poll() is None, 'Process exited: '+str(p.args[0]))
        rclpy.spin_once(node,timeout_sec=0.04)

def evaluate(cut, resumed):
    last = max((f for f in frames if f[0]<resumed),key=lambda f:f[0])
    require(last[0]-cut<0.25 and cut-last[0]<0.35, 'Check vision interruption timing')
    require(len([f for f in frames if f[0]>resumed])>=5, 'No fresh vision after resume')
    stops = [s for s in states if cut<=s[0]<resumed and s[1]=='STOP']
    require(stops and stops[0][2]=='stale vision', 'Expected STOP due to stale vision')
    # Find the first command in the uninterrupted zero run. Reject missing output.
    start_zero = next((i for i,c in enumerate(commands) if c[0]>=cut and c[2:]==(0.,0.)),None)
    require(start_zero is not None, 'No zero command')
    zs = commands[start_zero:]
    require(all(c[2:]==(0.,0.) for c in zs), 'Nonzero command after zero')
    require(abs(zs[0][0]-stops[0][0])<0.30,'STOP/command mismatch')
    require(all(s[1]=='STOP' for s in states if s[0]>=stops[0][0]),'STOP not latched')
    require(states[-1][0]>resumed+1.5 and zs[-1][0]>resumed+1.5, 'Status or velocity missing')
    window=[c for c in commands if c[0]>=cut-0.15]
    require(len(zs)>=20 and max(b[0]-a[0] for a,b in zip(window,window[1:]))<0.35,
            'Insufficient command coverage')
    wall=zs[0][0]-last[0]
    sim=zs[0][1]-last[1]
    print('Cause: STOP / stale vision')
    print(f'Last vision -> zero: {wall:.3f} s wall, {sim:.3f} s sim (limit 2.200 s)')
    print(f'Cut -> zero: {zs[0][0]-cut:.3f} s wall')
    print(f'Continuous zero: {len(zs)} samples, {zs[-1][0]-zs[0][0]:.2f} s')
    print(f'Vision restored; STOP held for {zs[-1][0]-min(f[0] for f in frames if f[0]>resumed):.2f} s after first new frame')
    require(0<=wall<=2.2 and 0<=sim<=2.2 and 0<=zs[0][0]-cut<=2.2, 'Delay outside limit')
    require(zs[-1][1]-zs[0][1]>0.5,'Simulation clock not advancing')
    recent=[o for o in odom if o[0]>=zs[-1][0]-0.5]
    require(len(recent)>=3 and all(abs(v)<0.012 and abs(w)<0.035 for _,v,w in recent),
            'Odometry not settled or missing')
    print('Odometry settled. PASS: simulated vision-output loss')

def run():
    print('Gazebo only | seed 17 | no GUI | logs:', log+'.log')
    print('[1/3] Starting isolated simulation and waiting for camera + odometry ...')
    start('ros2','launch','rc2027_exam','exam_sim.launch.py','track:=vision',
          'sensor_profile:=student','cube_seed:=17','gui:=false','rviz:=false')
    start(str(exe/'vision_localization'))
    vision=start(str(exe/'cube_check'))
    wait_until(lambda: len(odom)>10 and len(frames)>=5 and clock[0] is not None,120,'simulation startup')
    require(node.count_publishers(CMD)==0, 'Another velocity publisher')
    start(str(exe/'student_vision_mission'),'--drive','--ros-args','--params-file',str(params))
    print('[2/3] Waiting for MOVE and measured forward motion ...')
    def moving():
        return (states and states[-1][1]=='MOVE' and len(commands)>=6 and
                all(c[2]>0.08 for c in commands[-6:]) and odom[-1][1]>0.05
                and now()-odom[-1][0]<0.2 and now()-frames[-1][0]<0.2)
    wait_until(moving,45,'forward motion')
    require(node.count_publishers(CMD)==1, 'Unexpected velocity publisher count')
    print(f'[3/3] MOVE: cmd={commands[-1][2]:.3f}, odom={odom[-1][1]:.3f} m/s. Pausing cube_check ...')
    cut=now()
    events["cut_wall"]=cut
    vision.send_signal(signal.SIGSTOP)
    try:
        wait_until(lambda: now()-cut>=3.2,5,'observation')
    finally:
        vision.send_signal(signal.SIGCONT)
    resumed=now()
    events["resume_wall"]=resumed
    print('Resuming cube_check; checking zero commands ...')
    wait_until(lambda: len(frames)>=5 and frames[-5][0]>=resumed,5,'vision recovery')
    end=now()+2.0
    wait_until(lambda: now()>=end,4,'hold')
    evaluate(cut,resumed)

def cleanup():
    for p in reversed(launched):
        if p.poll() is None:
            p.send_signal(signal.SIGINT)
    for p in reversed(launched):
        try:
            p.wait(timeout=10)
        except subprocess.TimeoutExpired:
            if p.poll() is None:
                try: os.killpg(p.pid, signal.SIGTERM)
                except ProcessLookupError: pass
    node.destroy_node()
    if rclpy.ok(): rclpy.shutdown()

rclpy.init(args=[])
node=rclpy.create_node('ek_stop_observer')
node.create_subscription(Clock,'/clock',record_clock,qos_profile_sensor_data)
node.create_subscription(Twist,CMD,on_cmd,100)
node.create_subscription(String,'/exam/perception/status',on_frame,100)
node.create_subscription(String,'/exam/mission/status',on_state,100)
node.create_subscription(Odometry,'/exam/drive_controller/odom',on_odom,qos_profile_sensor_data)
with open(log+'.log','w') as detail:
    try:
        run()
    except (RuntimeError,KeyboardInterrupt,OSError) as exc:
        print('CHECK:',exc,'| Inspect',log+'.log')
        sys.exit(1)
    finally:
        cleanup()
        Path(log+'.json').write_text(json.dumps(dict(events=events,commands=commands,frames=frames,states=states,odom=odom)))
PY
