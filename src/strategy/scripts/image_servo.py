"""Current-image features and angular associations. No XY map or goal/path."""
import math
from itertools import product

def clamp(v,a,b):return max(a,min(b,v))
def wrap(a):return math.atan2(math.sin(a),math.cos(a))
def bearing(o,c):return math.atan2(c['cx']-o['center'][0],c['fx'])
def ball_feature(obj,c,roll=0.,pitch=0.):
    u,v=obj['center'];ray=(1.,-(u-c['cx'])/c['fx'],-(v-c['cy'])/c['fy'])
    cr,sr,cp,sp=math.cos(roll),math.sin(roll),math.cos(pitch),math.sin(pitch)
    x=cp*ray[0]+sp*(sr*ray[1]+cr*ray[2]);y=cr*ray[1]-sr*ray[2];z=-sp*ray[0]+cp*(sr*ray[1]+cr*ray[2])
    if z>=-.004:return None
    depth=-.0653/z
    if not .025<depth<2.6:return None
    return {'object':obj,'forward':x*depth,'lateral':y*depth,'bearing':math.atan2(y,x),'label':obj['label']}

def box_feature(obj,c,roll=0.,pitch=0.,extent=None):
    x,y,w,h=obj['bbox'];u=obj['center'][0]
    if x<2 or x+w>c.get('width',2*c['cx'])-2:return None
    clipped_bottom=y+h>=c.get('height',2*c['cy'])-2
    top=(y+1-c['cy'])/c['fy'];bottom=(y+h-1-c['cy'])/c['fy']
    half=extent if extent is not None else .04;measured=False
    if clipped_bottom:
        if top<=.01:return None
        depth=.0453/top-half
    else:
        if bottom<=.01:return None
        near=.0903/bottom
        if top>.01:
            far=.0453/top;estimate=(far-near)/2
            if .015<estimate<.10:half=estimate;measured=True
        depth=near+half
    if not .03<depth<2.6:return None
    lateral=(c['cx']-u)/c['fx']*depth
    return {'object':obj,'forward':depth,'lateral':lateral,'bearing':math.atan2(lateral,depth),'label':obj['label'],'half_extent':half,'extent_measured':measured}

class ImageGates:
    """Associate balls in angle/range feature space, not a spatial map.

    Commands use observed features and bounded short-occlusion predictions.
    Angular/range tracks identify partial pairs; no world robot pose or path is
    constructed.
    """
    def __init__(self,side):
        self.stamp=0.;self.side=side;self.tracks=[];self.visible={};self.pairs={};self.next_id=0;self.box_extents={}
    def predict(self,speed,gyro,yaw,dt):
        # Motion compensation associates features and supplies bounded occlusion
        # predictions. It produces no robot XY pose or waypoint/path.
        if not 0<dt<.2:return
        for t in self.tracks:
            angle=wrap(t['angle']-yaw);radius=t['distance']
            cs,sn=math.cos(angle),math.sin(angle)
            t['angle']=wrap(t['angle']+(speed*sn-.158*gyro*cs)/max(.04,radius)*dt)
            t['distance']=max(.025,radius-(speed*cs+.158*gyro*sn)*dt)
            t['depth']=t['distance']*math.cos(wrap(t['angle']-yaw-gyro*dt))
    def update(self,objects,c,roll,pitch,yaw,stamp):
        self.stamp=stamp;self.visible={};used=set();features=[]
        for o in objects:
            f=ball_feature(o,c,roll,pitch) if o['kind']=='ball' else box_feature(o,c,roll,pitch,self.box_extents.get(o['label']))
            if f:
                if f.get('extent_measured'):self.box_extents[o['label']]=f['half_extent']
                features.append(f)
        for f in sorted(features,key=lambda f:f['forward']):
            angle=wrap(yaw+f['bearing'])
            options=[t for t in self.tracks if t['label']==f['label'] and t['id'] not in used and stamp-t['time']<20]
            def score(t):return abs(wrap(angle-t['angle']))+1.5*abs(math.hypot(f['forward'],f['lateral'])-t['distance'])
            best=min(options,key=score,default=None)
            if best is None or score(best)>.24:
                best={'id':self.next_id,'label':f['label']};self.next_id+=1;self.tracks.append(best)
            best['seen']=best.get('seen',0)+1
            best.update(angle=angle,depth=f['forward'],distance=math.hypot(f['forward'],f['lateral']),time=stamp);used.add(best['id']);f['id']=best['id'];self.visible[best['id']]=f
        reds=[f for f in self.visible.values() if f['label']=='red_ball'];greens=[f for f in self.visible.values() if f['label']=='green_ball'];candidates=[]
        for r,g in product(reds,greens):
            dx=g['forward']-r['forward'];dy=g['lateral']-r['lateral'];width=math.hypot(dx,dy)
            nx,ny=-self.side*dy,self.side*dx
            if not .305<width<.365 or nx<.10*width:continue
            quality=abs(width-.34)
            candidates.append((quality,r,g,math.atan2(ny,nx),width))
        selected=set()
        for _,r,g,normal,width in sorted(candidates,key=lambda p:p[0]):
            if r['id'] in selected or g['id'] in selected:continue
            selected.update((r['id'],g['id']));key=(r['id'],g['id'])
            pair=self.pairs.setdefault(key,{'ids':key,'heading':wrap(yaw+normal),'observations':0})
            pair['heading']=wrap(pair['heading']+.15*wrap(yaw+normal-pair['heading']))
            pair.update(width=width,time=stamp,depth=(r['forward']+g['forward'])/2,angle=wrap(yaw+math.atan2(r['lateral']+g['lateral'],r['forward']+g['forward'])))
            pair['observations']+=1
    def feature(self,pair,yaw,max_age=1.2):
        red,green=(self.visible.get(i) for i in pair['ids']);normal=wrap(pair['heading']-yaw)
        predicted=False
        if red is None and green is None:
            features=[]
            for ident in pair['ids']:
                t=next((t for t in self.tracks if t['id']==ident),None)
                if t is None or self.stamp-t['time']>max_age:features.append(None);continue
                a=wrap(t['angle']-yaw)
                features.append({'forward':t['distance']*math.cos(a),'lateral':t['distance']*math.sin(a)})
            red,green=features;predicted=True
            if red is None and green is None:return None
        if red and green:
            x=(red['forward']+green['forward'])/2;y=(red['lateral']+green['lateral'])/2
        elif red or green:
            f=red or green;sign=1 if red else -1;half=pair['width']/2
            x=f['forward']+sign*half*self.side*math.sin(normal);y=f['lateral']-sign*half*self.side*math.cos(normal)
        else:return None
        return {'depth':x,'bearing':math.atan2(y,x+.158),'normal':normal,'predicted':predicted,'cross_bearing':math.atan2(y,x+.107),'root_distance':math.hypot(x+.107,y),'balls':2 if red and green else 1}
    def choose(self,used,yaw,stamp,last_heading=None):
        options=[]
        for pair in self.pairs.values():
            if set(pair['ids'])&used or math.cos(pair['heading']-yaw)<-.35:continue
            tracks=[t for t in self.tracks if t['id'] in pair['ids']]
            if max(stamp-t['time'] for t in tracks)>15:continue
            depth=sum(t['distance']*math.cos(wrap(t['angle']-yaw)) for t in tracks)/2
            if depth<-.02:continue
            options.append((sum(t['distance'] for t in tracks)/2,pair))
        if options:return min(options,key=lambda p:p[0])[1]
        # A near straight continuation can be observed through a single ball
        # while the other is occluded. Infer the missing half from gate width
        # and the last visually measured normal, never from arena coordinates.
        if last_heading is None or abs(wrap(last_heading-yaw))>.8:return None
        normal=wrap(last_heading-yaw);inferred=[]
        for ident,f in self.visible.items():
            if ident in used or f['label'] not in ('red_ball','green_ball'):continue
            t=next(t for t in self.tracks if t['id']==ident)
            if t['seen']<3:continue
            sign=1 if f['label']=='red_ball' else -1
            x=f['forward']+sign*.17*self.side*math.sin(normal)+.107
            y=f['lateral']-sign*.17*self.side*math.cos(normal)
            ahead=x*math.cos(normal)+y*math.sin(normal);lateral=-x*math.sin(normal)+y*math.cos(normal)
            if not .04<ahead<.65 or abs(lateral)>.15:continue
            dummy=-ident-1;ids=(ident,dummy) if sign==1 else (dummy,ident)
            pair={'ids':ids,'heading':last_heading,'width':.34,'time':stamp,'depth':x-.107,'angle':wrap(yaw+math.atan2(y,x)),'observations':3,'inferred':True}
            inferred.append((math.hypot(x,y),pair))
        if not inferred:return None
        pair=min(inferred,key=lambda p:p[0])[1];self.pairs[pair['ids']]=pair;return pair

    def passage(self,used,yaw,stamp):
        for pair in self.pairs.values():
            if set(pair['ids'])&used or pair['observations']<3:continue
            normal=wrap(pair['heading']-yaw)
            if math.cos(normal)<.5:continue
            f=self.feature(pair,yaw,max_age=6.)
            if f is None:continue
            x=f['root_distance']*math.cos(f['cross_bearing']);y=f['root_distance']*math.sin(f['cross_bearing'])
            ahead=x*math.cos(normal)+y*math.sin(normal)
            lateral=-x*math.sin(normal)+y*math.cos(normal)
            if ahead>.06:pair['pass_armed']=True
            if pair.get('pass_armed') and -.12<ahead<-.005 and abs(lateral)<.075:
                return pair
        return None
