"""Simulated restaurant service. Nav2 gets its obstacle data from laser scans."""
from pathlib import Path
from room import *
from rclpy.action import ActionClient
from nav2_msgs.action import NavigateToPose
from action_msgs.msg import GoalStatus
import csv

class Service:
    def __init__(self,node,out):
        self.clients=[ActionClient(node,NavigateToPose,f'/robot{i+1}/navigate_to_pose') for i in range(4)]
        self.order=[2,3,4,0,1]
        self.trip=[0]*3
        self.wait=[0.]*4
        self.queue=[]
        self.transfer=None
        self.fail=[0]*4
        self.jobs={}
        self.out=out/'fahrten.csv'
        self.out.write_text('sim_s,robot,ziel,status\n')
        self.done=False
    def step(self,now):
        if self.done:return
        if self.transfer is not None and now>=self.transfer:
            owner=self.queue.pop(0)
            self.transfer=None
            print(f'Teller von Robot {owner+1} übernommen. Freigabe.')
            with self.out.open('a') as f:
                csv.writer(f).writerow([round(now,2),4,f'Teller Robot {owner+1}','OK'])
        for i,c in enumerate(self.clients):
            if now<self.wait[i]:continue
            if i==3:
                if not self.queue or self.transfer is not None:continue
                label=f'Abholung Robot {self.queue[0]+1}'
                x,y=pickup(self.queue[0])
                yaw=math.pi/2
            else:
                if self.trip[i]>=10 or i in self.queue:continue
                back=self.trip[i]%2
                j=self.order[self.trip[i]//2]
                label='Küche' if back else 'Tisch '+str(i*5+j+1)
                x,y=home(i) if back else table(i,j)
                yaw=-math.pi/2 if back else 0.
            if i not in self.jobs:
                msg=NavigateToPose.Goal()
                msg.pose.header.frame_id='map'
                pose=msg.pose.pose
                pose.position.x=x;pose.position.y=y
                pose.orientation.z=math.sin(yaw/2)
                pose.orientation.w=math.cos(yaw/2)
                print(f'Robot {i+1} → {label}')
                self.jobs[i]=(c.send_goal_async(msg),None,now)
                continue
            future,handle,since=self.jobs[i]
            if not future.done():
                if now-since>210 and handle is not None:
                    handle.cancel_goal_async();self.jobs[i]=(future,handle,float('inf'))
                continue
            res=future.result()
            if handle is None and res.accepted:
                self.jobs[i]=(res.get_result_async(),res,now)
                continue
            ok=handle is not None and res.status==GoalStatus.STATUS_SUCCEEDED
            del self.jobs[i]
            with self.out.open('a') as f:csv.writer(f).writerow([round(now,2),i+1,label,'OK' if ok else 'Fehler'])
            if ok:
                self.fail[i]=0
                if i==3:
                    self.transfer=now+4
                    print(f'Küchenroboter bei Robot {self.queue[0]+1} – Tellerübergabe (4 s)')
                    continue
                self.trip[i]+=1
                if back:
                    self.queue.append(i)
                    print(f'Robot {i+1} wartet auf Abholung. Warteschlange: {[n+1 for n in self.queue]}')
                    continue
                self.wait[i]=now+4
                print(f'Robot {i+1}: {label} erreicht, 4 Sekunden Pause')
            else:
                self.fail[i]+=1;self.wait[i]=now+6
                if i!=3 and self.fail[i]>=3:
                    self.trip[i]=11
                    print(f'Robot {i+1}: Auftrag blockiert, angehalten.')
                else:print(f'Robot {i+1}: Ziel nicht erreicht, neuer Versuch in 6 s.')
        if min(self.trip)>=10 and not self.queue:
            self.done=True
            print('Durchlauf beendet.',self.trip.count(10),'von 3 Touren abgeschlossen.',self.out)
