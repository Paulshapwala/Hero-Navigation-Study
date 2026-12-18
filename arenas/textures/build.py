"""Bake metre-scaled floor and barrier UVs from the loader's physical wall boxes."""
from pathlib import Path
import sys
import numpy as np
from PIL import Image, ImageDraw

out = Path(__file__).resolve().parent
sys.path.insert(0, str(out.parents[1]))
from testbed.arena import layout
rng = np.random.default_rng(67)
# Four metres, 512 pixels per metre. Fine aggregate and mottled concrete.
n = 2048
grain = rng.normal(0, 6, (n,n)).astype('f')
for size, strength in [(16,2.4),(80,1.8),(450,2.1)]:
    grain += np.asarray(Image.fromarray(rng.normal(0,strength,(size,size)).astype('f')).resize((n,n),Image.Resampling.BICUBIC))
floor = Image.fromarray(np.clip(grain[:,:,None]+[190,199,199],0,255).astype('uint8'))
d = ImageDraw.Draw(floor)
for i in range(256,n,256):
    for a,b in [((i,0),(i,n)),((0,i),(n,i))]:
        d.line([a,b],(141,157,160),3)
    for j in range(256,n,256):
        d.line((i-11,j,i+11,j),(74,106,115),4)
        d.line((i,j-11,i,j+11),(74,106,115),4)
for k in range(4):
    d=ImageDraw.Draw(floor)
    d.line((52,52,n-52,52),(43,96,107),6)
    for i in range(128,n,64):
        d.line((i,57,i,57+(18 if i%256==0 else 9)),(43,96,107),4)
    d.line((56,132,56,56,132,56),(237,147,36),12)
    floor=floor.transpose(Image.Transpose.ROTATE_90)
# Side panels repeat every 50 cm with recessed seams, fasteners and a safety rail.
wall=Image.new('RGB',(512,280),(37,66,81))
d=ImageDraw.Draw(wall)
for y in range(280):
    d.line((0,y,511,y),(32+y//16,61+y//12,76+y//10))
for start in (0,256):
    d.rectangle((start,0,start+4,279),(15,34,43))
    d.line((start+5,0,start+5,279),(92,119,128),2)
    for x in (start+17,start+240):
        for y in (62,230):
            d.ellipse((x-4,y-4,x+4,y+4),(23,42,49))
            d.ellipse((x-2,y-3,x+2,y+1),(155,173,176))
d.rectangle((0,0,511,13),(23,47,61))
d.rectangle((0,21,511,39),(251,169,44))
d.rectangle((0,254,511,279),(22,41,51))
cap=Image.new('RGB',(512,512),(47,85,98))
d=ImageDraw.Draw(cap)
# Outer edge trim and repeated groups of diagonal safety marks.
d.rectangle((0,0,511,511),(45,79,93))
for y in (12,490):
    d.rectangle((0,y,511,y+8),(109,147,156))
for x in (10,38,66):
    d.polygon([(x,100),(x+16,100),(x+30,412),(x+14,412)],(255,177,49))
d.rectangle((502,0,511,511),(19,43,56))
wall.save(out/'panel.png')
cap.save(out/'cap.png')
floor.save(out/'floor.png')
(out/'lab.mtl').write_text(''.join(f'newmtl {name}\nKd 1 1 1\nmap_Kd {name}.png\n\n' for name in ('floor','panel','cap')))

for index in range(8):
    lines=['mtllib lab.mtl']
    vertex=1
    def quad(points,uv):
        global vertex
        lines.extend('v %.6f %.6f %.6f'%p for p in points)
        lines.extend('vt %.6f %.6f'%p for p in uv)
        for face in [(0,1,2),(0,2,3)]:
            lines.append('f '+' '.join(f'{vertex+i}/{vertex+i}' for i in face))
        vertex+=4
    lines.append('usemtl floor')
    # Clip the slab under the rounded outer corners.
    for y0,y1,half in [(-2,-1.95,1.8),(-1.95,-1.90,1.91),(-1.90,-1.80,1.96),
                       (-1.80,1.80,2),(1.80,1.90,1.96),(1.90,1.95,1.91),(1.95,2,1.8)]:
        strip=[(-half,y0,0),(half,y0,0),(half,y1,0),(-half,y1,0)]
        quad(strip,[(u/4+.5,v/4+.5) for u,v,_ in strip])
    boxes=layout(index)
    for material in ('panel','cap'):
        lines.append('usemtl '+material)
        for x,y,w,h in boxes:
            a,b=x-w/2,x+w/2
            c,e=y-h/2,y+h/2
            ring=[(a,c),(b,c),(b,e),(a,e)]
            if material=='cap':
                quad([(u,v,.27) for u,v in ring],([(u*2,(v-c)/h) for u,v in ring] if w>h and h<.12 else
                      [(v*2,(u-a)/w) for u,v in ring] if w<.12 and h>.12 else
                      [(u*2,v*2) for u,v in ring]))
            else:
                for p,q in zip(ring,ring[1:]+ring[:1]):
                    u,v=(p[0],q[0]) if p[1]==q[1] else (p[1],q[1])
                    quad([(*p,0),(*q,0),(*q,.27),(*p,.27)],[(2*u,0),(2*v,0),(2*v,1),(2*u,1)])
    (out/f'arena_{index}.obj').write_text('\n'.join(lines)+'\n')
