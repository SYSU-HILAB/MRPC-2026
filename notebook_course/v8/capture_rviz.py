#!/usr/bin/env python3
"""Capture only an RViz X11 window owned by the specified course session."""
import argparse
import ctypes as C
import json
from pathlib import Path
import time
from PyQt5.QtWidgets import QApplication


def session_windows(log_directory):
    tag=('ROS_LOG_DIR='+str(log_directory)).encode();pids=[]
    for path in Path('/proc').glob('[0-9]*'):
        try:
            if tag in (path/'environ').read_bytes().split(b'\0') and b'rviz' in (path/'cmdline').read_bytes():pids.append(int(path.name))
        except OSError:pass
    x=C.cdll.LoadLibrary('libX11.so.6');x.XOpenDisplay.restype=C.c_void_p;display=x.XOpenDisplay(None)
    if not display:raise RuntimeError('No X11 display')
    x.XDefaultRootWindow.argtypes=[C.c_void_p];x.XDefaultRootWindow.restype=C.c_ulong
    x.XInternAtom.argtypes=[C.c_void_p,C.c_char_p,C.c_int];x.XInternAtom.restype=C.c_ulong
    x.XQueryTree.argtypes=[C.c_void_p,C.c_ulong,C.POINTER(C.c_ulong),C.POINTER(C.c_ulong),C.POINTER(C.POINTER(C.c_ulong)),C.POINTER(C.c_uint)]
    x.XGetWindowProperty.argtypes=[C.c_void_p,C.c_ulong,C.c_ulong,C.c_long,C.c_long,C.c_int,C.c_ulong,C.POINTER(C.c_ulong),C.POINTER(C.c_int),C.POINTER(C.c_ulong),C.POINTER(C.c_ulong),C.POINTER(C.POINTER(C.c_ubyte))]
    atom=x.XInternAtom(display,b'_NET_WM_PID',False)
    def owner(w):
        typ=C.c_ulong();fmt=C.c_int();n=C.c_ulong();after=C.c_ulong();data=C.POINTER(C.c_ubyte)()
        x.XGetWindowProperty(display,w,atom,0,1,False,0,C.byref(typ),C.byref(fmt),C.byref(n),C.byref(after),C.byref(data))
        value=C.cast(data,C.POINTER(C.c_ulong))[0] if n.value else None
        if data:x.XFree(data)
        return value
    def windows(w,depth=3):
        if owner(w) in pids:yield w
        if depth:
            root=C.c_ulong();parent=C.c_ulong();children=C.POINTER(C.c_ulong)();n=C.c_uint()
            x.XQueryTree(display,w,C.byref(root),C.byref(parent),C.byref(children),C.byref(n))
            for i in range(n.value):yield from windows(children[i],depth-1)
            if children:x.XFree(children)
    result=list(windows(x.XDefaultRootWindow(display)))
    x.XCloseDisplay.argtypes=[C.c_void_p];x.XCloseDisplay(display)
    return result


def capture(app, window_ids):
    images=[app.primaryScreen().grabWindow(w) for w in window_ids]
    images=[p for p in images if not p.isNull() and p.width()>=600]
    if not images:raise RuntimeError('No visible RViz window for this session')
    image=max(images,key=lambda p:p.width()*p.height())
    pixels=image.toImage()
    colors={pixels.pixelColor(x,y).rgb() for x in range(0,pixels.width(),20)
            for y in range(0,pixels.height(),20)}
    if len(colors)<8:raise RuntimeError('RViz capture is blank')
    return image


def main():
    p=argparse.ArgumentParser();p.add_argument('--log-directory',type=Path,required=True)
    p.add_argument('--output',type=Path,required=True)
    p.add_argument('--fps',type=float,default=0,help='0: one PNG; otherwise timestamped real RViz frames')
    p.add_argument('--start',type=float,default=5.);p.add_argument('--end',type=float,default=20.)
    a=p.parse_args();app=QApplication([])
    if not a.fps:
        image=capture(app,session_windows(a.log_directory))
        a.output.parent.mkdir(parents=True,exist_ok=True);image.save(str(a.output))
        print(a.output,image.width(),image.height());return
    if not 0<a.fps<=30 or a.end<=a.start:p.error('Invalid recording interval')
    import rospy
    rospy.init_node('rviz_course_recording',anonymous=True,disable_signals=True)
    a.output.mkdir(parents=True,exist_ok=False)
    frames=[];windows=[];next_frame=a.start;deadline=time.monotonic()+120
    while time.monotonic()<deadline:
        app.processEvents();stamp=rospy.Time.now().to_sec()
        if stamp>=a.end:break
        if stamp>=next_frame:
            if not windows:windows=session_windows(a.log_directory)
            try:picture=capture(app,windows)
            except RuntimeError:
                windows=[];time.sleep(.02);continue
            filename='%05d.png'%len(frames);picture.save(str(a.output/filename))
            frames.append(dict(file=filename,simulation_s=stamp,wall_s=time.monotonic()))
            next_frame=stamp+1/a.fps
        time.sleep(.005)
    record=dict(source='original ROS RViz window',requested_fps=a.fps,start_s=a.start,end_s=a.end,
                playback='one second of simulation per second of playback',frames=frames)
    (a.output/'frames.json').write_text(json.dumps(record,indent=2))
    if len(frames)<5:raise RuntimeError('Too few actual RViz frames')
    print(len(frames),'real RViz frames saved')


if __name__=='__main__':main()
