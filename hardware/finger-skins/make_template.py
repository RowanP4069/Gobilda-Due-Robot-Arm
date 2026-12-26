# Draws the full-size (1:1) A4 cutting template for the gripper's foam-core finger skins, and checks the shape.
# V1: cut freehand, no template (OLD below: outline read from photos, +-2 mm). V2: pad faces tapered to meet along their length.
# Usage: python3 make_template.py     (needs reportlab and shapely; writes finger-skins-template.pdf beside this script)
# Finger frame, mm: origin on the pivot, x towards the other finger, z up the arm. Arm: goBILDA 1914-0014-0072.
import math, os
from reportlab.pdfgen import canvas
from reportlab.lib.pagesizes import A4
from reportlab.lib.units import mm
from reportlab.lib.colors import HexColor as H, black, white
from reportlab.platypus import Paragraph
from reportlab.lib.styles import ParagraphStyle
from shapely.geometry import Polygon, Point, LineString
from shapely import affinity

VERSION = 'V2'
TH = 9.0      # degrees each finger leans in when closed; the pad faces are tapered by this
P = 24.0      # pivot to centreline (60T mod 0.8 gears)
HOLES = (40, 72)   # bolt holes used, from the pivot
t = math.radians(TH)
edge=lambda z:(P-z*math.sin(t))/math.cos(t)           # pad face, arm frame: lies on the centreline at 9 deg
ZB, ZT = 27.0, 91.0   # pad face, bottom and top; the bottom clears the finger's own gear
# A: skin, front and back of each finger
A=[(-11,ZB),(edge(ZB),ZB),(edge(ZT),ZT),(4.4,ZT+.5),(-3.9,87),(-7.5,80),(-8.5,64),(-9.7,46)]
OLD=[(-11,24),(13.5,30),(13.6,43),(10.9,74),(8.7,90),(4.4,91.5),(-3.9,87),(-7.5,80),(-8.5,64),(-9.7,46)]
arm_x=lambda z:16.1-(z)*8/71.1+.05
# B: optional filler between the skins, against the arm's edge
B=[(arm_x(ZB)+.5,ZB),(edge(ZB),ZB),(edge(76),76),(arm_x(76)+.5,76)]
taper=Polygon([(-15.9,1.78),(15.9,1.78),(7.95,72.89),(-7.95,72.89)])
arm=Point(0,0).buffer(16,64).union(Point(0,72).buffer(8,64)).union(taper)
gear=Point(0,0).buffer(24.8,64)

# Checks
pA,pB,pO=map(Polygon,(A,B,OLD))
def pair(p,c,lean=0):
    L=affinity.translate(affinity.rotate(p,-(c+lean),origin=(0,0)),-P,0)
    R=affinity.translate(affinity.rotate(affinity.scale(p,-1,1,origin=(0,0)),c-lean,origin=(0,0)),P,0)
    return L,R
def shut(p,lean=0):
    lo,hi=-5,30
    while hi-lo>1e-4:
        m=(lo+hi)/2; L,R=pair(p,m,lean)
        if L.intersection(R).area>1e-6 : hi=m
        else: lo=m
    return lo
def contact(p,lean,tol):   # length of facing edge with gap under tol at shut
    s=shut(p,lean); L,R=pair(p,s,lean); return s,L.boundary.intersection(R.buffer(tol)).length
for n,p in(('V1',pO),('V2',pA)):
    for lean in(0,1.5): print(n,'lean',lean,'shut %.2f contact %.1f mm (gap<0.5)'%contact(p,lean,.5))
print('A vs own gear gap',round(pA.distance(gear),2),' B vs arm gap',round(pB.distance(arm),2))
g2=affinity.translate(gear,2*P,0)
print('A vs other gear, min over 9 to -175 deg:',round(min(affinity.rotate(pA,-c,origin=(0,0)).distance(g2) for c in range(-175,10)),2))
print('A size',pA.bounds,'edge',LineString(A[1:3]).length,'B width',edge(ZB)-arm_x(ZB)-.5,edge(76)-arm_x(76)-.5)
print('max radius of A from pivot',max(math.hypot(*q) for q in A),'V1',max(math.hypot(*q) for q in OLD))

# Drawing
c=canvas.Canvas(os.path.join(os.path.dirname(os.path.abspath(__file__)),'finger-skins-template.pdf'),pagesize=A4,invariant=1)
c.setTitle(f'Gripper finger skins: foam-core template {VERSION}'); c.setViewerPreference('PrintScaling','None')
BLUE,GREY=H('#0b62c4'),H('#8a8a8a')
def pen(col=black,w=.8,d=None): c.setStrokeColor(col); c.setLineWidth(w); c.setDash(*(d or ([],0)))
def poly(pts,fill=None):
    p=c.beginPath(); p.moveTo(pts[0][0]*mm,pts[0][1]*mm)
    for x,y in pts[1:]: p.lineTo(x*mm,y*mm)
    p.close(); c.setFillColor(fill or white); c.drawPath(p,stroke=1,fill=1 if fill else 0); c.setFillColor(black)
def ln(a,b,x,y): c.line(a*mm,b*mm,x*mm,y*mm)
def txt(x,y,s,sz=8,col=black,al='c',b=False,rot=0):
    c.saveState(); c.translate(x*mm,y*mm); c.rotate(rot); c.setFillColor(col); c.setFont('Helvetica-Bold' if b else 'Helvetica',sz)
    {'c':c.drawCentredString,'l':c.drawString,'r':c.drawRightString}[al](0,0,s); c.restoreState()
txt(15,283,f'Gripper finger skins: foam-core template {VERSION}',15,al='l',b=True)
txt(15,277.5,'Full size. Cut on the solid lines, blade square to the board. Dimensions in mm. Not yet cut and tested.',9,H('#444444'),'l')
pen(); ln(55,267,155,267)
for i in range(0,101,10): ln(55+i,267,55+i,267+(4 if i%50==0 else 2.5))
txt(105,262.5,'This line must measure exactly 100 mm. Print at 100% / "actual size".')
Y0=187-27
for i,ox in enumerate((28,69,110,151)):
    tr=lambda q:(ox+q[0],Y0+q[1])
    pen(black,.7); poly([tr(q) for q in A])
    for z in HOLES:
        pen(black,.6); c.circle(ox*mm,(Y0+z)*mm,2*mm); ln(ox-3.2,Y0+z,ox+3.2,Y0+z); ln(ox,Y0+z-3.2,ox,Y0+z+3.2)
    a,b=tr(A[1]),tr(A[2]); pen(BLUE,2); ln(*a,*b)
    mx,my=(a[0]+b[0])/2,(a[1]+b[1])/2; txt(mx-2.2,my,'PAD FACE',7.5,BLUE,b=True,rot=90+TH)
    txt(ox-4.5,Y0+55,f'A{i+1}',12,b=True)
    txt(ox+3,Y0+30,'gear end',7,GREY)
for i,ox in enumerate((169,181)):
    tr=lambda q:(ox+q[0],Y0+q[1]); pen(black,.7); poly([tr(q) for q in B])
    a,b=tr(B[1]),tr(B[2]); pen(BLUE,2); ln(*a,*b)
    txt(ox+arm_x(45)+3.1,Y0+45,f'B{i+1}',8,b=True)
txt(105,180.5,'A: cut 4, all the same (turn two over). Holes 4 mm, 32 mm apart.          B: optional filler, cut 2, built up to 4 mm thick.',8.5)
# closed view
cx,cy=64,58
def T(pts,side,ang):
    r=math.radians(ang); out=[]
    for x,z in pts:
        X=x*math.cos(r)+z*math.sin(r); Z=-x*math.sin(r)+z*math.cos(r)
        out.append((cx+side*(-P+X),cy+Z))
    return out
txt(cx,160,'Fingers closed, full size',11,b=True)
for s in(1,-1):
    pen(GREY,.5); c.circle((cx-s*P)*mm,cy*mm,24*mm); 
    poly(T(list(arm.simplify(.02).exterior.coords),s,TH),H('#dfe5ea'))
for s in(1,-1):
    pen(black,.7); c.setFillAlpha(.75); poly(T(A,s,TH),H('#f3d9a4')); c.setFillAlpha(1)
    pen(H('#b03030'),.8,([2.5,2],0)); poly(T(OLD,s,TH))
    for z in HOLES:
        (x,y),=T([(0,z)],s,TH); pen(black,.6); c.circle(x*mm,y*mm,2*mm)
h=lambda z:cy+T([(edge(z),z)],1,TH)[0][1]-cy
pen(BLUE,2); ln(cx,h(ZB),cx,h(ZT))
pen(H('#b03030'),.8,([2.5,2],0)); ln(14,27,22,27); txt(24,26,'V1 skins, cut freehand (approximate, from photos)',8,al='l')
pen(BLUE,2); ln(14,22,22,22); txt(24,21,'V2 contact line, about 65 mm long',8,al='l')
st=ParagraphStyle('a',fontName='Helvetica',fontSize=9.2,leading=12,leftIndent=13,bulletFontName='Helvetica-Bold',bulletFontSize=9.2)
y=163; txt(120,160,'Making and fitting',11,al='l',b=True); y=157
for i,s in enumerate(['Check the 100 mm line, then hold one paper <b>A</b> on a finger. Both holes must line up with the bolts, and the pad face goes towards the other finger.',
 'Cut four <b>A</b>. The pad face matters most: one straight cut against a steel rule.',
 'Bolt two to each finger, front and back, using the same two holes as V1 (40 and 72 mm from the pivot).',
 'Optional: glue a <b>B</b> between the two skins, against the edge of the arm. It fills the 4 mm gap, making the pad about 15 mm wide, and supports the overhang.',
 'If you add a grip layer to the pad faces, trim each face back by that layer\'s thickness.',
 'Close slowly from 1200 \u00b5s. Expect the pads to meet along their full length near 1040 \u00b5s. Stop at contact.',
 'Then open slowly to 2200 \u00b5s and check that nothing fouls.'],1):
    p=Paragraph(s,st,bulletText=f'{i}.'); _,hh=p.wrap(75*mm,900); y-=hh/mm; p.drawOn(c,120*mm,y*mm); y-=1.6
c.save()
