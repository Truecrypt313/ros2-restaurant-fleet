"""Restaurant, 21 × 20 m. Dimensions in metres, origin in the dining room."""
import math
import xml.etree.ElementTree as ET
import numpy as np
from PIL import Image,ImageDraw
import yaml

CENTRES=(-7.,0.,7.)
ROWS=(-6.,-3.,0.,3.,6.)
HOME=-7.55
LANE=-8.57
RES=.05
OX,OY=-11.,-10.5
COLORS=['.04 .45 .82','.03 .58 .34','.87 .19 .14']
WOOD='.52 .25 .10'
OAK='.82 .55 .31'
DARK='.09 .12 .16'
IVORY='.98 .94 .84'
TEAL='.04 .31 .31'
GOLD='.99 .60 .14'
def home(i):return (2.5,LANE) if i==3 else (CENTRES[i]-1.,HOME)
def pickup(i):return home(i)[0],LANE
def table(i,j):return CENTRES[i]-.42,ROWS[j]
def paths():
    for i,c in enumerate(CENTRES):
        for k,y in enumerate((-4.5,-1.5,4.5)):
            role='staff' if k==1 else 'guest'
            yield f'{role}_{i}_{k}',c-2.85,c+2.7,y,.64+.04*((i+k)%4),(.5*i+.7*k)%2
def person_color(i):return [TEAL,'.79 .26 .15','.28 .35 .74','.74 .39 .08','.52 .21 .47','.16 .48 .38'][i%6]
class Scene:
    def __init__(self,path):
        self.xml=ET.parse(path)
        self.w=self.xml.find('world')
        self.w.remove(self.w.find("model[@name='turtlebot3_world']"))
        self.img=Image.new('L',(440,420),254)
        self.draw=ImageDraw.Draw(self.img)
        self.idx=0
    def model(self,name,x,y,yaw=0):
        m=ET.SubElement(self.w,'model',name=name)
        ET.SubElement(m,'static').text='true'
        ET.SubElement(m,'pose').text=f'{x} {y} 0 0 0 {yaw}'
        self.body=ET.SubElement(m,'link',name='body')
    def part(self,x,y,z,size,color,solid=False,angle=0):
        self.idx+=1
        for tag in (('visual','collision') if solid else ('visual',)):
            n=ET.SubElement(self.body,tag,name=f'{tag}_{self.idx}')
            ET.SubElement(n,'pose').text=f'{x} {y} {z} 0 0 {angle}'
            g=ET.SubElement(n,'geometry')
            if len(size)==3:
                ET.SubElement(ET.SubElement(g,'box'),'size').text=' '.join(map(str,size))
            else:
                sh=ET.SubElement(g,'cylinder' if len(size)==2 else 'sphere')
                ET.SubElement(sh,'radius').text=str(size[0])
                if len(size)==2:ET.SubElement(sh,'length').text=str(size[1])
            if tag=='visual':
                mat=ET.SubElement(n,'material')
                for t in ('ambient','diffuse'):ET.SubElement(mat,t).text=color+' 1'
    def rect(self,x,y,w,d):
        a,b=round((x-w/2-OX)/RES),round((y-d/2-OY)/RES)
        self.draw.rectangle((a,b,a+round(w/RES)-1,b+round(d/RES)-1),fill=0)
    def block(self,x,y,w,d,h,col):
        self.part(x,y,h/2,(w,d,h),col,True)
        self.rect(x,y,w,d)
    def human(self,name,x,y,angle,n,sitting=False,staff=False):
        self.model(name,x,y,angle)
        p=self.part
        skin=['.92 .64 .44','.61 .34 .20','.37 .20 .14'][n%3]
        shirt=IVORY if staff else person_color(n)
        waist=.57 if sitting else .89
        for sign in (-1,1):
            leg=.22 if sitting else 0
            h=.44 if sitting else .90
            p(leg,sign*.096,h/2+.015,(.079,h),DARK,not sitting)
            p(leg+.045,sign*.096,.055,(.225,.135,.10),DARK)
            if sitting:p(.12,sign*.09,.495,(.35,.15,.13),DARK)
            p(0,sign*.217,waist+.29,(.057,.45),shirt)
            p(0,sign*.217,waist+.045,(.061,),skin)
        p(0,0,waist+.26,(.184,.57),shirt)
        p(0,0,waist+.67,(.146,),skin)
        p(-.018,0,waist+.747,(.141,.088),DARK if n%2 else WOOD)
        p(.14,0,waist+.66,(.032,),skin)
        if staff:
            p(.17,0,waist+.11,(.06,.27,.39),TEAL)
            p(.19,0,waist+.415,(.05,.125,.065),DARK)
            p(0,0,waist+.807,(.165,.052),IVORY)
    def build(self,path):
        self.model('restaurant',0,0)
        p=self.part
        p(0,0,.001,(21,20,.002),'.80 .74 .63')
        for s in (-1,1):
            self.block(10.5*s,0,.18,20.2,1.05,TEAL)
            self.block(0,10*s,21,.18,1.05,TEAL)
        p(0,LANE,.005,(19.5,1.05,.003),'.62 .48 .69')
        guests=[]
        for i,c in enumerate(CENTRES):
            p(c-1.,-.4,.003,(2.25,18,.003),'.52 .62 .59')
            self.block(c,-9.6,5.1,.64,.91,TEAL)
            p(c,-9.6,.96,(5.22,.72,.10),OAK)
            p(c,-9.6,1.02,(4.8,.08,.03),COLORS[i])
            p(c-1.,LANE,.008,(.39,.008),GOLD)
            p(c-1.,HOME,.007,(.46,.008),COLORS[i])
            for j,y in enumerate(ROWS):
                x=c+.98
                # One pedestal per table and two chairs.
                self.part(x,y,.37,(.26,.74),WOOD,True)
                self.part(x,y,.78,(1.48,1.03,.095),OAK,True)
                self.rect(x,y,1.5,1.05)
                self.part(x,y,.835,(.34,1.04,.012),TEAL)
                self.part(x,y,.918,(.065,.16),GOLD)
                self.part(x,y,1.043,(.10,),'.18 .53 .25')
                for s in (-1,1):
                    self.part(x,y+s*.29,.84,(.165,.022),IVORY)
                    self.part(x+.32,y+s*.26,.91,(.048,.15),'.31 .62 .70')
                    cy=y+s*.804
                    self.part(x,cy,.25,(.43,.395,.5),WOOD,True)
                    self.part(x,cy,.49,(.48,.43,.075),TEAL)
                    self.part(x,cy+s*.195,.69,(.46,.065,.51),TEAL)
                    self.rect(x,cy,.50,.48)
                    if not (j in (1,3) and s==1):guests.append((x,cy,-s*math.pi/2))
        for i,(x,y,a) in enumerate(guests):self.human(f'diner_{i+1}',x,y,a,i,True)
        for i,(name,l,r,y,v,t) in enumerate(paths()):
            self.human(name,l+(r-l)*(1-abs(1-t)),y,0 if t<1 else math.pi,i+1,staff=name.startswith('staff'))
        gui=ET.SubElement(self.w,'gui',fullscreen='false')
        ET.SubElement(ET.SubElement(gui,'camera',name='restaurant_view'),'pose').text='0 -13 26 0 1.11 1.5708'
        self.xml.write(path,encoding='utf-8')
        self.img.transpose(Image.Transpose.FLIP_TOP_BOTTOM).save(path.with_suffix('.pgm'))
        path.with_suffix('.yaml').write_text(yaml.safe_dump(dict(image=path.with_suffix('.pgm').name,origin=[OX,OY,0.],resolution=RES,mode='trinary',negate=0,free_thresh=.196,occupied_thresh=.65)))
