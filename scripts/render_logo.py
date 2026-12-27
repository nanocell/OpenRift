#!/usr/bin/env python3
# Copyright 2026, Van Aarde Krynauw and OpenRift contributors
# SPDX-License-Identifier: BSL-1.0
"""Makes OpenRift's splash picture and icon.

render_logo.py ISLAND_PREVIEW OUTPUT   writes splash.png, openrift.ico and show.png, all icon sizes on dark and light

The splash is the island itself, drawn by island-preview with the edges of its triangles. The icon is drawn here and
turned into pixels by Microsoft Edge. splash.jpg is splash.png saved with quality 93.
"""
import os
import struct
import subprocess
import sys
import zlib

PREVIEW, H = os.path.abspath(sys.argv[1]), os.path.abspath(sys.argv[2])
ISLAND = os.path.dirname(os.path.abspath(__file__)) + '/../src/xrt/targets/steamvr_drv/resources/environments/island'
os.makedirs(H, exist_ok=True)
EDGE=r'C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe'
def P(pts,f,extra=''): return '<polygon points="%s" fill="%s" %s/>'%(' '.join('%g,%g'%p for p in pts),f,extra)
def art(detail):
    # 256 x 256. detail 2: everything with the wireframe, 1: fewer parts, 0: only what reads in 16 pixels.
    s=['<rect width="256" height="256" fill="url(#sky)"/>']
    if detail:
        s+=[P([(-10,170),(62,52),(140,170)],'#8d9bab'),P([(62,52),(62,170),(140,170)],'#6f7f92'),P([(62,52),(36,95),(50,104),(62,92)],'#ffffff'),P([(62,52),(62,92),(76,106),(88,92)],'#d9e8f1')]
    else: s+=[P([(-20,172),(58,58),(136,172)],'#8291a4'),P([(58,58),(26,104),(58,96),(90,104)],'#fff')]
    # Water in facets, sand to the right in front.
    s.append('<rect y="166" width="256" height="90" fill="#35b3cc"/>')
    if detail:
        w=[(0,166),(70,166),(150,166),(0,205),(52,196),(110,204),(0,256),(84,256)]
        t=[(0,1,4,'#4cc6d9'),(0,4,3,'#2fa9c4'),(1,5,4,'#38b7cd'),(1,2,5,'#58d0de'),(3,4,6,'#2a9fbc'),(4,7,6,'#33aec6'),(4,5,7,'#2ba3bf')]
        s+=[P([w[a],w[b],w[c]],f) for a,b,c,f in t]
    sand=[(64,256),(104,216),(150,196),(210,188),(256,192),(256,256),(150,256),(196,222)]
    s.append(P([sand[i] for i in (0,1,2,3,4,5)],'#f0cf94'))
    tri=[(0,1,6,'#e6bf80'),(1,7,6,'#f3d49c'),(1,2,7,'#ecc88c'),(2,3,7,'#f7dcaa'),(3,4,7,'#edca90'),(4,5,7,'#e5be80'),(5,6,7,'#f0cf94')]
    if detail: s+=[P([sand[a],sand[b],sand[c]],f) for a,b,c,f in tri]
    # The palm, leaning a little to the left.
    b=1 if detail else 1.35
    trunk=[(178-12*b,206),(178+12*b,206),(168+8*b,150),(150+7*b,92),(150-7*b,92),(158-8*b,150)]
    s.append(P(trunk,'#8a5a34'))
    if detail: s.append(P([trunk[1],trunk[2],trunk[3],(150,92),(168,150),(178,206)],'#6d4427'))
    c=(150,86); d='#2f9e4a'
    leaves=[((126,34),(76,36),(118,66)),((178,32),(228,40),(184,66)),((108,58),(48,100),(112,90)),((196,58),(252,106),(190,90)),((122,96),(92,152),(142,110)),((180,96),(206,152),(158,110))]
    cols=[('#5cc46a','#2f9448'),('#7ad684','#3aa551'),('#4dba60','#288a41'),('#66ca73','#329a4a'),('#3fae55','#237a3a'),('#4dba60','#26803c')]
    if detail:
        for (a,tip,z),(f,g) in zip(leaves,cols): s+=[P([c,a,tip],f),P([c,tip,z],g)]
    else:
        for a,tip,z in (((110,30),(62,34),(110,76)),((190,30),(244,38),(190,76)),((90,56),(40,122),(112,104)),((214,56),(256,126),(190,104)),((106,96),(92,160),(146,120)),((196,96),(214,160),(156,120))): s.append(P([c,a,tip,z],d))
    if detail==2:
        L=[]
        def line(p,q,near):
            L.append('<line x1="%g" y1="%g" x2="%g" y2="%g" stroke-opacity="%.2f"/>'%(*p,*q,near))
        for a,b2,c2,_ in tri:
            for i,j in ((a,b2),(b2,c2),(c2,a)): line(sand[i],sand[j],.95 if (sand[i][1]+sand[j][1])/2>215 else .7)
        for a,b2,c2,_ in t:
            for i,j in ((a,b2),(b2,c2),(c2,a)): line(w[i],w[j],max(0,min(.8,((w[i][1]+w[j][1])/2-170)/60)))
        for a,tip,z in leaves:
            for p,q in ((c,a),(a,tip),(tip,z),(z,c),(c,tip)): line(p,q,.38)
        s.append('<g stroke="#fff" stroke-width="2.4" stroke-linecap="round">%s</g>'%''.join(L))
    return ''.join(s)
def svg(n):
    detail=2 if n>=48 else 1 if n>=24 else 0
    # A thin light edge keeps it apart from dark and light taskbars.
    r=48 if n>32 else 40
    return f'''<svg xmlns="http://www.w3.org/2000/svg" width="{n}" height="{n}" viewBox="0 0 256 256"><defs><linearGradient id="sky" x1="0" y1="0" x2="0" y2="1"><stop offset="0" stop-color="#2f8fd6"/><stop offset=".65" stop-color="#a9def5"/></linearGradient><clipPath id="c"><rect width="256" height="256" rx="{r}"/></clipPath></defs><g clip-path="url(#c)">{art(detail)}</g></svg>'''
SIZES=[16,20,24,32,40,48,64,256]
# All sizes in one page, cut apart afterwards.
def read_png(p):
    d=open(p,'rb').read(); i=8; z=b''
    while i<len(d):
        n,=struct.unpack('>I',d[i:i+4]); t=d[i+4:i+8]; b=d[i+8:i+8+n]; i+=12+n
        if t==b'IHDR': w,h,_,ct=struct.unpack('>IIBB',b[:10])
        if t==b'IDAT': z+=b
    ch={6:4,2:3}[ct]; raw=zlib.decompress(z); out=bytearray(); prev=bytearray(w*ch)
    for y in range(h):
        f=raw[y*(w*ch+1)]; l=bytearray(raw[y*(w*ch+1)+1:(y+1)*(w*ch+1)])
        for x in range(w*ch):
            a=l[x-ch] if x>=ch else 0; b=prev[x]; c=prev[x-ch] if x>=ch else 0
            if f==1:l[x]=(l[x]+a)&255
            elif f==2:l[x]=(l[x]+b)&255
            elif f==3:l[x]=(l[x]+(a+b)//2)&255
            elif f==4:
                q=a+b-c;pa,pb,pc=abs(q-a),abs(q-b),abs(q-c);l[x]=(l[x]+(a if pa<=pb and pa<=pc else b if pb<=pc else c))&255
        out+=l; prev=l
    return w,h,ch,bytes(out)
def page(name,body,w,h,bg):
    open(H+'/'+name+'.html','w').write(f'<body style="margin:0;background:{bg}">{body}')
    subprocess.run([EDGE,'--headless=new','--disable-gpu','--hide-scrollbars','--force-device-scale-factor=1','--user-data-dir='+H+'/edge','--default-background-color=00000000',f'--window-size={w},{h}','--screenshot='+H+'/'+name+'.png','file:///'+H.replace('\\','/')+'/'+name+'.html'],check=True,capture_output=True,timeout=60)
def png(path,w,h,raw,ch=4):
    d=b''.join(b'\0'+raw[y*w*ch:(y+1)*w*ch] for y in range(h))
    c=lambda t,b:struct.pack('>I',len(b))+t+b+struct.pack('>I',zlib.crc32(t+b))
    open(path,'wb').write(b'\x89PNG\r\n\x1a\n'+c(b'IHDR',struct.pack('>IIBBBBB',w,h,8,6 if ch==4 else 2,0,0,0))+c(b'IDAT',zlib.compress(d,9))+c(b'IEND',b''))
# Seconds, size, direction, eye, angle, and where the edges fade.
SPLASH = '61 1920 1080 14 -3 -12.6 1.7 4.8 50 4 15 .75 1.5'.split()
png(H + '/splash.png', 1920, 1080, subprocess.run([PREVIEW, 'logo', ISLAND] + SPLASH, capture_output=True, check=True).stdout)
place=lambda x,y,n:f'<div style="position:absolute;left:{x}px;top:{y}px;line-height:0">{svg(n)}</div>'
x=0; body=''; at={}
for n in SIZES: body+=place(x,0,n); at[n]=x; x+=n+8
page('sizes',body,1000,400,'transparent')
w,h,ch,d=read_png(H+'/sizes.png'); assert ch==4,ch
files=[]
for n in SIZES:
    raw=b''.join(d[(y*w+at[n])*4:(y*w+at[n]+n)*4] for y in range(n)); png(H+f'/icon{n}.png',n,n,raw); files.append(open(H+f'/icon{n}.png','rb').read())
o=6+16*len(SIZES); head=struct.pack('<HHH',0,1,len(SIZES)); 
for n,f in zip(SIZES,files): head+=struct.pack('<BBBBHHII',n%256,n%256,0,0,1,32,len(f),o); o+=len(f)
open(H+'/openrift.ico','wb').write(head+b''.join(files))
b='<div style="position:absolute;width:820px;height:300px;background:#1a1f28"></div><div style="position:absolute;top:300px;width:820px;height:300px;background:#f3f3f3"></div>'
for k in range(2):
    x=20
    for n in reversed(SIZES): b+=place(x,300*k+20,n); x+=n+18
    x=294
    for n in (16,24,32): b+=f'<div style="position:absolute;left:{x}px;top:{300*k+110}px"><img src="icon{n}.png" style="width:{n*5}px;image-rendering:pixelated"></div>'; x+=n*5+12
page('show',b,820,600,'#fff')
