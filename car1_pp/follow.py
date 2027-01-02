"""car_1 guarded, bounded, forward-only Pure Pursuit trial on the Jetson."""
import argparse
import math
import os
import select
import signal
import sys
import time
import numpy as np
from scripts.car1_geometry import load_geometry

G = load_geometry()

clock = time.monotonic
P = '/robot_1/preview/'
CMD = '/car_1/cmd_vel'
TOPICS = dict(path=P+'path', valid=P+'waypoint_valid', goal=P+'way_point',
              pose='/robot_1/state_estimation', terrain='/robot_1/terrain_map', wheel='/odom')
SOURCES = dict(path='localPlanner',valid='multi_tare_planner_node',goal='multi_tare_planner_node',
               pose='fastlio_bridge',terrain='terrainAnalysis',wheel='wheeltec_robot')
LIMIT = dict(path=.25, valid=1.5, goal=1.5, pose=.25, terrain=.30, wheel=.25)


def pursuit(points, offset, limit=G["max_curvature"]):
    # offset is vehicle origin forward of rear axle in metres.
    if len(points)<2 or not np.isfinite(points).all():
        return 'empty', 0.
    if math.hypot(*points[0])>.08 or math.hypot(*points[-1])<.20:
        return 'end/origin', 0.
    lookahead=None
    prev=points[0]
    for x,y in points[1:]:
        if x < -.001 or x<prev[0]-.002 or math.hypot(x-prev[0],y-prev[1])>.1:
            return 'reverse/gap', 0.
        prev=x,y
        if lookahead is None and math.hypot(x,y)>=.60:
            lookahead=(x,y)
    x,y=lookahead or points[-1]
    x+=offset
    if x<=.10:
        return 'behind', 0.
    k=2*y/(x*x+y*y)
    if abs(k)>limit:
        return 'curvature', 0.
    return 'ready', k


def clear(obs, pose, offset, k, *, drive=False):
    # Check terrain above the local planner threshold along a short swept arc.
    px,py,yaw=pose
    c,s=math.cos(yaw),math.sin(yaw)
    dx,dy=obs[:,0]-px,obs[:,1]-py
    x,y=c*dx+s*dy+offset, -s*dx+c*dy
    # Keep the original live-drive envelope as a floor pending field validation.
    front = max(G['front'], .38 if drive else 0.)
    rear = max(G['rear'], .38 if drive else 0.)
    width = max(G['half_width'], .36 if drive else 0.)
    steps = math.ceil(G['horizon']/.05)
    for i in range(steps+1):
        d=i*G['horizon']/steps
        a=d*k
        cx,cy=(math.sin(a)/k,(1-math.cos(a))/k) if abs(k)>1e-6 else (d,0.)
        ca,sa=math.cos(a),math.sin(a)
        u,v=(x-cx)*ca+(y-cy)*sa-offset, -(x-cx)*sa+(y-cy)*ca
        if np.any((u>=-rear)&(u<=front)&(np.abs(v)<=width)):
            return False
    return True


class Inputs:
    def __init__(self, offset, drive=False):
        self.drive=drive
        self.offset=offset
        self.rows={}
        self.active=False
        self.trip=''
        self.invalid_at=-math.inf

    def fail(self,reason):
        if self.active and not self.trip:
            self.trip=reason

    def put(self,key,value,stamp,t):
        old=self.rows.get(key)
        if old and (t-old[0]>LIMIT[key] or stamp<old[1]):
            self.fail('gap/rollback '+key)
        self.rows[key]=(t,stamp,value)
        if value is None or (key=='valid' and not value):
            self.fail('goal revoked' if key=='valid' else 'invalid '+key)
            if key=='valid':
                self.invalid_at=t

    def evaluate(self,t,now):
        if self.trip:
            return self.trip,0.
        for name,limit in LIMIT.items():
            if name not in self.rows:
                return 'missing '+name,0.
            receipt,stamp,val=self.rows[name]
            if val is None or not 0<=t-receipt<limit or not -.05<=now-stamp<limit:
                return ('bad/stale %s age=%.0fms receipt=%.0fms decoded=%s' %
                        (name,(now-stamp)*1000,(t-receipt)*1000,val is not None)),0.
        r=self.rows
        if not r['valid'][2] or min(r['goal'][0],r['path'][0])<=self.invalid_at:
            return 'no goal',0.
        if abs(r['path'][1]-r['pose'][1])>.16 or abs(r['terrain'][1]-r['pose'][1])>.20:
            return ('skew path-pose=%+.0fms terrain-pose=%+.0fms' %
                    ((r['path'][1]-r['pose'][1])*1000,(r['terrain'][1]-r['pose'][1])*1000)),0.
        if abs(r['wheel'][2])>(.15 if self.active else .015):
            return 'wheel speed',0.
        pose=r['pose'][2]
        gx,gy=r['goal'][2]
        if math.hypot(gx-pose[0],gy-pose[1])<.18:
            return 'waypoint reached',0.
        reason,k=pursuit(r['path'][2],self.offset)
        if reason=='ready' and not clear(r['terrain'][2],pose,self.offset,k,drive=self.drive):
            return 'obstacle',0.
        return reason,k


def decode(key,m):
    if key=='valid':
        return m.data
    expected={'path':'robot_1/vehicle','wheel':'odom_combined'}.get(key,'robot_1/map')
    if m.header.frame_id!=expected:
        return None
    if key=='path':
        pts=[(p.pose.position.x,p.pose.position.y) for p in m.poses]
        return pts if len(pts)>=2 and np.isfinite(pts).all() else None
    if key=='goal':
        return (m.point.x,m.point.y) if np.isfinite([m.point.x,m.point.y,m.point.z]).all() else None
    if key=='wheel':
        v=m.twist.twist.linear.x
        return v if m.child_frame_id=='base_footprint' and math.isfinite(v) else None
    if key=='pose':
        p,q=m.pose.pose.position,m.pose.pose.orientation
        if (m.child_frame_id!='robot_1/sensor' or not np.isfinite([p.x,p.y,p.z,q.x,q.y,q.z,q.w]).all()
                or abs(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w-1)>.01 or q.x*q.x+q.y*q.y>.025):
            return None
        return p.x,p.y,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
    from sensor_msgs_py.point_cloud2 import read_points
    cloud=read_points(m,field_names=['x','y','intensity'])
    if not len(cloud) or not all(np.isfinite(cloud[n]).all() for n in ('x','y','intensity')):
        return None
    mask=cloud['intensity']>.15
    return np.column_stack((cloud['x'][mask],cloud['y'][mask]))


def run(a):
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from geometry_msgs.msg import Twist,PointStamped
    from nav_msgs.msg import Path,Odometry
    from sensor_msgs.msg import PointCloud2
    from std_msgs.msg import Bool
    from std_srvs.srv import Trigger
    rclpy.init(args=[],signal_handler_options=SignalHandlerOptions.NO)
    node=rclpy.create_node('car1_pure_pursuit')
    state=Inputs(a.offset, a.drive)
    interrupted=False
    def interrupt(*args):
        nonlocal interrupted
        interrupted=True
    for sig in [signal.SIGINT,signal.SIGTERM,signal.SIGHUP]:
        signal.signal(sig,interrupt)
    def now():
        return node.get_clock().now().nanoseconds*1e-9
    def receive(key,m):
        stamp=now() if key=='valid' else m.header.stamp.sec+m.header.stamp.nanosec*1e-9
        value=decode(key,m)
        if key=='terrain' and value is not None and state.active and 'pose' in state.rows:
            pose=state.rows['pose'][2]
            if pose is not None and not clear(value,pose,a.offset,0.,drive=a.drive):
                state.fail('obstacle')
        if key=='path':
            if value is None:
                state.fail(f'invalid path frame={m.header.frame_id} points={len(m.poses)}')
            else:
                reason,_=pursuit(value,a.offset)
                if reason!='ready':
                    state.fail('path rejected '+reason)
        if now()-stamp>=LIMIT[key] or now()-stamp<-.05:
            state.fail('timestamp '+key)
        state.put(key,value,stamp,clock())
    for key,typ in dict(path=Path,valid=Bool,goal=PointStamped,pose=Odometry,terrain=PointCloud2,wheel=Odometry).items():
        qos=QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT) if key in ('terrain','pose','wheel') else 5
        node.create_subscription(typ,TOPICS[key],lambda m,k=key:receive(k,m),qos)
    arm=node.create_client(Trigger,'/chassis/arm')
    stop=node.create_client(Trigger,'/chassis/stop')
    def call(client):
        if not client.wait_for_service(timeout_sec=.4):
            return False
        f=client.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(node,f,timeout_sec=1.)
        if not f.done() or f.result() is None:
            return False
        print(f.result().message,flush=True)
        return f.result().success
    def check():
        for key,topic in TOPICS.items():
            endpoints=node.get_publishers_info_by_topic(topic)
            if len(endpoints)!=1 or endpoints[0].node_name!=SOURCES[key]:
                return 'check source '+topic,0.
        if node.count_publishers(CMD)!=(1 if pub else 0):
            return 'control source',0.
        subs=node.get_subscriptions_info_by_topic(CMD)
        if sum(s.node_name=='wheeltec_robot' for s in subs)!=1:
            return 'chassis channel',0.
        return state.evaluate(clock(),now())
    pub=None
    requested=False
    try:
        if node.get_parameter('use_sim_time').value:
            raise RuntimeError('simulation clock')
        start=clock()
        good=None
        report=0.
        shown=None
        if a.drive:
            print('正在检查输入，暂未解锁。Ctrl+C 取消。',flush=True)
        while not interrupted:
            rclpy.spin_once(node,timeout_sec=.01)
            t=clock()
            reason,k=check()
            good=(good or t) if reason=='ready' else None
            ok=good is not None and t-good>=.6
            if not a.drive:
                if t>=report:
                    print('READY' if ok else reason,'k=%.3f'%k,flush=True)
                    report=t+.5
                if t-start>a.seconds: return
                continue
            # Only the prompt is quiet. Keep spinning and rechecking every input.
            status='READY' if ok else reason
            if status.split()[0] != (shown or 'none').split()[0]:
                if ok:
                    if sys.stdin.isatty():
                        import termios
                        termios.tcflush(sys.stdin,termios.TCIFLUSH)
                    print('READY k=%.3f  确认安全后输入 GO 并回车启动，其他输入退出。'%k,flush=True)
                elif shown=='READY':
                    print('\n就绪已撤销，未解锁：',reason,flush=True)
                elif reason!='ready':
                    print('等待：',reason,flush=True)
                shown=status
            if select.select([sys.stdin],[],[],0)[0]:
                if sys.stdin.readline().strip()!='GO' or not ok or check()[0]!='ready':
                    print('取消，未解锁');return
                break
        if interrupted:return
        state.active=True
        requested=True
        if not stop.service_is_ready() or not call(arm) or interrupted or check()[0]!='ready':
            print('解锁或复检失败');return
        pub=node.create_publisher(Twist,CMD,1)
        deadline=clock()+1.
        while not interrupted and pub.get_subscription_count()<1 and clock()<deadline:
            rclpy.spin_once(node,timeout_sec=.01)
        if interrupted or pub.get_subscription_count()<1:return
        start=last=clock()
        report=start
        while not interrupted:
            t=clock()
            if t-last>.18:
                print('STOP 控制循环调度超时，间隔 %.3f 秒'%(t-last));break
            if t-start>=a.seconds:
                print('已达到设定运行时长，结束本次行驶');break
            reason,k=check()
            if reason!='ready' or pub.get_subscription_count()<1:
                print('STOP',reason);break
            if select.select([sys.stdin],[],[],0)[0]:
                print('操作员停止');break
            if t-start>1.2 and state.rows['wheel'][2]<.008:
                print('STOP 无前进反馈');break
            if state.rows['wheel'][2]<-.015:
                print('STOP 反向反馈');break
            msg=Twist()
            msg.linear.x=min(.08,.2*(t-start))
            msg.angular.z=k*msg.linear.x
            if interrupted or clock()-last>.18:break
            pub.publish(msg)
            last=t
            if t>=report:
                print('t=%.2f v=%.3f w=%.3f wheel=%.3f'%(t-start,msg.linear.x,msg.angular.z,state.rows['wheel'][2]),flush=True)
                report=t+.25
            while not interrupted and clock()<t+.05:
                rclpy.spin_once(node,timeout_sec=max(0.,t+.05-clock()))
    finally:
        if requested:
            if pub is not None:
                for _ in range(4):
                    pub.publish(Twist());time.sleep(.02)
            if not call(stop):
                print('未收到停车确认，立即硬件急停！',flush=True)
        node.destroy_node()
        rclpy.shutdown()


if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('--offset',type=float,default=G['imu_ahead'],help='IMU centre forward of rear axle (m)')
    p.add_argument('--seconds',type=int,default=5,choices=range(1,61),metavar='1-60',
                   help='单次运行时长（秒），默认 5 秒，最长 60 秒')
    p.add_argument('--drive',action='store_true')
    args=p.parse_args()
    if G['max_curvature'] > .50: p.error('实验曲率仅限离线分析')
    if args.offset != G['imu_ahead']: p.error('偏移量与 config/vehicles/car_1.yaml 不一致')
    if not 0<=args.offset<=.45:p.error('检查后轴到 IMU 的纵向距离，单位米')
    if os.getenv('ROS_LOCALHOST_ONLY')!='1' or os.getenv('ROS_DOMAIN_ID')!='0':
        p.error('要求 car_1 本机域 0，ROS_LOCALHOST_ONLY=1')
    if args.drive and not sys.stdin.isatty():p.error('实车模式需要交互终端')
    run(args)
