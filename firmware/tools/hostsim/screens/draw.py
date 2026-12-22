import sys
from PIL import Image, ImageDraw, ImageFont
def rgb(c):
    c=int(c); return (((c>>11)&31)*255//31, ((c>>5)&63)*255//63, (c&31)*255//31)
log=open(sys.argv[1]).read().split('\n')
# take the last complete frame
frames=[]; cur=None
for l in log:
    if l=='FRAME': cur=[]
    elif l=='PUSH' and cur is not None: frames.append(cur); cur=None
    elif cur is not None: cur.append(l)
fr=frames[int(sys.argv[3]) if len(sys.argv)>3 else -1]
S=2
im=Image.new('RGB',(320*S,240*S)); d=ImageDraw.Draw(im)
R='/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf'; B='/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf'
fonts={0:ImageFont.truetype(R,8*S),1:ImageFont.truetype(R,12*S),2:ImageFont.truetype(B,12*S),3:ImageFont.truetype(R,16*S),4:ImageFont.truetype(B,16*S),5:ImageFont.truetype(B,23*S),6:ImageFont.truetype(B,31*S)}
datum=0; tc=(255,255,255)
anch={0:'lt',1:'mt',2:'lm',3:'mm',4:'rm',5:'mb'}
for l in fr:
    p=l.split(' ')
    k=p[0]
    if k=='fillScreen': d.rectangle([0,0,320*S,240*S],fill=rgb(p[1]))
    elif k=='datum': datum=int(p[1])
    elif k=='tcolor': tc=rgb(p[1])
    elif k=='fillRect':
        x,y,w,h,c=map(int,p[1:]); 
        if w>0 and h>0: d.rectangle([x*S,y*S,(x+w)*S-1,(y+h)*S-1],fill=rgb(c))
    elif k=='drawRect':
        x,y,w,h,c=map(int,p[1:]); d.rectangle([x*S,y*S,(x+w)*S-1,(y+h)*S-1],outline=rgb(c),width=S)
    elif k=='drawCircle':
        x,y,r,c=map(int,p[1:]); d.ellipse([(x-r)*S,(y-r)*S,(x+r)*S,(y+r)*S],outline=rgb(c),width=S)
    elif k=='fillCircle':
        x,y,r,c=map(int,p[1:]); d.ellipse([(x-r)*S,(y-r)*S,(x+r)*S,(y+r)*S],fill=rgb(c))
    elif k=='line':
        a,b,c2,e,c=map(int,p[1:]); d.line([a*S,b*S,c2*S,e*S],fill=rgb(c),width=S)
    elif k=='text':
        head,txt=l.split('|',1); _,x,y,f=head.split(' ')
        d.text((int(x)*S,int(y)*S),txt,fill=tc,font=fonts[int(f)],anchor=anch[datum])
im.save(sys.argv[2])
