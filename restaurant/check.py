from room import *

from scipy import ndimage
def verify(scene,out):
    d=ndimage.distance_transform_edt(np.asarray(scene.img)>200)*RES
    labels,_=ndimage.label(d>.38)
    def pixel(x,y):return int((y-OY)/RES),int((x-OX)/RES)
    for i in range(3):
        start=labels[pixel(*home(i))]
        assert start and all(labels[pixel(*table(i,j))]==start for j in range(5))
    assert len(list(paths()))==9
    for name,l,r,y,v,t in paths():
        assert all(d[pixel(x,y)]>.25 for x in np.linspace(l,r,200))
    print('OK: 3 Küchenplätze, 15 erreichbare Tischziele und 9 freie Laufwege.')
    import service, contextlib,io
    from types import SimpleNamespace as Obj
    from unittest.mock import patch
    def resolved(x):return Obj(done=lambda:True,result=lambda:x)
    class Client:
        def __init__(self,*args):self.goals=[]
        def send_goal_async(self,msg):
            p=msg.pose.pose.position
            self.goals.append((p.x,p.y))
            return resolved(Obj(accepted=True,get_result_async=lambda:resolved(Obj(status=4))))
    with patch.object(service,'ActionClient',Client),contextlib.redirect_stdout(io.StringIO()):
        test=service.Service(None,out)
        for t in range(500):test.step(t)
        assert test.done and test.trip==[10]*3
        for i,c in enumerate(test.clients[:3]):
            assert c.goals[1::2]==[home(i)]*5
            assert set(c.goals[::2])=={table(i,j) for j in range(5)}
        assert test.clients[3].goals==[pickup(i) for i in range(3)]*5
        assert test.out.read_text().count("Teller Robot")==15
        for i in range(4):
            ctrl=yaml.safe_load((out/f'robot{i+1}.yaml').read_text())['controller_server']['ros__parameters']
            assert ctrl['FollowPath']['xy_goal_tolerance'] <= ctrl['general_goal_checker']['xy_goal_tolerance']
        for first in range(3):
            solo=service.Service(None,out)
            solo.wait[:3]=[100.]*3
            solo.wait[first]=0.
            for t in range(20):
                solo.step(t)
                if solo.trip[first]==2:break
            assert solo.clients[3].goals==[pickup(first)]
            assert sum(solo.trip)==2
        test.out.unlink()
    print('OK: Jede einzelne Rückkehr löst sofort eine Abholung aus.')
    print('Trockenlauf mit simulierten Nav2-Antworten: 15 Lieferungen, 15 Rückfahrten.')
