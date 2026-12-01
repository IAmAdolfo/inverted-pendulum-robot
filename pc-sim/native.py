"""Build and load the SAME C calculations used by the STM32 firmware.

Uses the Python standard library plus Visual Studio C tools on Windows or cc on Linux.
Every DLL is content-addressed so Windows never overwrites a loaded library.
"""
from pathlib import Path
import ctypes as ct
import hashlib
import os
import subprocess

HERE = Path(__file__).resolve().parent
FIRMWARE = HERE.parent / 'shared'
SOURCES = [FIRMWARE/'rover_control.c', FIRMWARE/'rover_control.h',
           HERE/'controller_parameters.h', HERE/'native_bridge.c', HERE.parent/'shared/rover_config.h', HERE.parent/'shared/rover_stop.h']
SOURCES += [FIRMWARE/name for name in ["rover_encoder.c","rover_encoder.h","rover_odometry.c","rover_odometry.h","rover_motor.c","rover_motor.h","rover_types.h","rover_trajectory.c","rover_trajectory.h","rover_time_warp.c","rover_time_warp.h","rover_yaw.c","rover_yaw.h","rover_dynamics.c","rover_dynamics.h","rover_course.h"]]
BUILD = HERE/'build'

def fingerprint():
    h = hashlib.sha256()
    for p in SOURCES:
        h.update(p.name.encode()); h.update(p.read_bytes())
    return h.hexdigest()

def compiler_setup():
    # vswhere finds Community/Professional/BuildTools installations without
    # requiring their compiler to be on the user's normal PATH.
    pf = Path(os.environ.get('ProgramFiles(x86)', r'C:\Program Files (x86)'))
    vswhere = pf/'Microsoft Visual Studio/Installer/vswhere.exe'
    if vswhere.exists():
        result = subprocess.run([str(vswhere), '-latest', '-products', '*',
            '-requires', 'Microsoft.VisualStudio.Component.VC.Tools.x86.x64',
            '-property', 'installationPath'], capture_output=True, text=True, check=True)
        if result.stdout.strip():
            p = Path(result.stdout.strip())/'VC/Auxiliary/Build/vcvars64.bat'
            if p.exists(): return p
    p = Path(r'C:\Program Files\Microsoft Visual Studio\2022\Community\VC\Auxiliary\Build\vcvars64.bat')
    if p.exists(): return p
    raise RuntimeError('Install Visual Studio Build Tools with Desktop development with C++, then restart.')

def build(force=False):
    stamp = fingerprint()
    BUILD.mkdir(exist_ok=True)
    suffix = '.dll' if os.name == 'nt' else '.so'
    dll = BUILD/('controller_'+stamp+suffix)
    if force and dll.exists():
        # A loaded DLL cannot be overwritten on Windows. A fresh name also
        # ensures an explicit rebuild really invokes the compiler.
        import time
        dll = BUILD/('controller_'+stamp+'_'+str(time.time_ns())+suffix)
    if not dll.exists():
        if os.name == 'nt':
            setup = compiler_setup()
            # Shell metacharacters inside quotes except % are fine; reject % and
            # newlines because cmd expands variables even inside quoted arguments.
            for p in [HERE,FIRMWARE,BUILD,setup]:
                if any(c in str(p) for c in '%\r\n"'): raise RuntimeError('Move the repository to a path without percent signs or quotes.')
            script = BUILD/'compile.cmd'
            script.write_text('@echo off\ncall "'+str(setup)+'" >nul\nif errorlevel 1 exit /b 1\n'
                'cl /nologo /LD /std:c11 /O2 /fp:precise /W3 '
                '/I"'+str(FIRMWARE)+'" /I"'+str(HERE)+'" '
                '"'+str(HERE/'native_bridge.c')+'" '+ ' '.join('"'+str(p)+'"' for p in SOURCES if p.parent==FIRMWARE and p.suffix=='.c')+' '
                '/Fe:"'+str(dll)+'" /link /INCREMENTAL:NO\n', encoding='utf-8')
            result = subprocess.run(['cmd.exe','/d','/c',str(script)],cwd=BUILD,
                capture_output=True,text=True,timeout=90)
        else:
            sources = [str(p) for p in SOURCES if p.parent == FIRMWARE and p.suffix == '.c']
            result = subprocess.run(['cc', '-shared', '-fPIC', '-std=c11', '-O2',
                '-I'+str(FIRMWARE), '-I'+str(HERE), str(HERE/'native_bridge.c'),
                *sources, '-lm', '-o', str(dll)], cwd=BUILD,
                capture_output=True, text=True, timeout=90)
        (BUILD/'last-build.txt').write_text(result.stdout+result.stderr,encoding='utf-8')
        if result.returncode or not dll.exists():
            raise RuntimeError('C build failed. Fix the source and rebuild.\n'+(result.stdout+result.stderr)[-6000:])
    if fingerprint()!=stamp: raise RuntimeError('Source changed during compilation; rebuild again.')
    return Controller(dll,stamp)

class Controller:
    def __init__(self,path,stamp):
        self.stamp=stamp; self.dll=ct.CDLL(str(path))
        for name in ('sim_course_distance', 'sim_course_turn'):
            fn=getattr(self.dll,name);fn.argtypes=[ct.c_uint];fn.restype=ct.c_double
        ptr=ct.POINTER(ct.c_double)
        self.dll.sim_course_heading_tolerance.argtypes=[ct.c_uint,ct.c_double]
        self.dll.sim_course_heading_tolerance.restype=ct.c_double
        self.dll.sim_config.argtypes=[ptr];self.dll.sim_config.restype=ct.c_int
        self.dll.sim_control.argtypes=[ptr,ptr,ct.c_double,ptr];self.dll.sim_control.restype=ct.c_int
        self.dll.sim_normal_stop.argtypes=[ct.c_double,ct.c_double,ptr,ptr];self.dll.sim_normal_stop.restype=ct.c_int
        self.dll.sim_needs_early_stop.argtypes=[ct.c_double,ct.c_double];self.dll.sim_needs_early_stop.restype=ct.c_int
        values=(ct.c_double*19)()
        if not self.dll.sim_config(values): raise RuntimeError('Invalid controller_parameters.h configuration.')
        self.K=list(values[:4])
        names=['dt','radius','cpr','R','kt','ke','b','motors','current_cap','force_cap','duty_cap','angle_limit','battery_min','battery_max','balance_failure_angle']
        self.config=dict(zip(names,values[4:]))
        if not 0.002<=self.config['dt']<=0.1: raise RuntimeError('PC simulator supports sample_s from 0.002 to 0.1 seconds.')
    def step(self,x,battery,reference=(0,0,0,0)):
        out=(ct.c_double*9)()
        status=self.dll.sim_control((ct.c_double*4)(*x),(ct.c_double*4)(*reference),battery,out)
        return status,list(out)

    def normal_stop(self,speed,battery,state):
        out=(ct.c_double*9)();timer=(ct.c_double*3)(*state,0)
        status=self.dll.sim_normal_stop(speed,battery,timer,out)
        return status,list(out),bool(timer[2]),list(timer[:2])

    def needs_early_stop(self,speed,battery):
        return bool(self.dll.sim_needs_early_stop(speed,battery))

# Cache by source fingerprint, not by an assumed permanent DLL version.
_odometry_controller = None
def odometry_library():
    global _odometry_controller
    stamp=fingerprint()
    if _odometry_controller is None or _odometry_controller.stamp!=stamp:
        _odometry_controller=build()
    dll=_odometry_controller.dll
    dll.sim_odometry_size.argtypes=[]
    dll.sim_odometry_size.restype=ct.c_uint
    dll.sim_odometry_reset.argtypes=[ct.c_void_p]
    dll.sim_odometry_reset.restype=ct.c_int
    dll.sim_odometry_update.argtypes=[ct.c_void_p,ct.c_uint32,ct.c_uint32,
        ct.c_double,ct.c_double,ct.c_double,ct.c_double,ct.c_double,ct.POINTER(ct.c_double)]
    dll.sim_odometry_update.restype=ct.c_int
    return dll

def trajectory_function():
    dll=odometry_library()
    fn=dll.sim_trajectory
    fn.argtypes=[ct.c_double]*5+[ct.POINTER(ct.c_double)]
    fn.restype=ct.c_int
    return fn

def time_warp_function():
    fn=odometry_library().sim_time_warp
    ptr=ct.POINTER(ct.c_double)
    fn.argtypes=[ptr,ct.c_double,ct.c_double,ct.c_int,ptr,ct.c_double,ct.c_int]
    fn.restype=ct.c_int
    return fn

def yaw_function(allocation=False):
    dll=odometry_library()
    fn=dll.sim_yaw_allocate if allocation else dll.sim_yaw_command
    fn.argtypes=[ct.c_double]*(6 if allocation else 9)+[ct.POINTER(ct.c_double)]
    fn.restype=ct.c_int
    return fn

def yaw_mix_function():
    fn=odometry_library().sim_yaw_mix
    ptr=ct.POINTER(ct.c_double)
    fn.argtypes=[ptr,ct.c_int,ptr]
    fn.restype=ct.c_int
    return fn

from functools import lru_cache
@lru_cache(maxsize=8)
def _dynamics_function(name,stamp):
    fn=getattr(odometry_library(),'sim_'+name)
    ptr=ct.POINTER(ct.c_double)
    fn.argtypes=([ct.c_double]*8 if name=='yaw_dynamics' else [ptr]*3+[ct.c_double]*{'traction':1,'rhs':2,'rk4':3}[name])+[ptr]
    fn.restype=ct.c_int
    return fn

def dynamics_function(name):
    return _dynamics_function(name,fingerprint())
