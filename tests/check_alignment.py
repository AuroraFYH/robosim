"""Verify registration with a synthetic occlusion, invalid depth and pure translation."""
import ctypes
import numpy as np
from pathlib import Path

lib=ctypes.CDLL(str(Path('install/robot_gazebo/lib/libt01_align.so').resolve()))
align=lib.register_depth
a=np.ctypeslib.ndpointer(np.float32,flags='C_CONTIGUOUS')
b=np.ctypeslib.ndpointer(np.float64,flags='C_CONTIGUOUS')
align.argtypes=[a,ctypes.c_int,ctypes.c_int]*2+[b]*3
align.restype=None
k=np.array([100.,0.,2.,0.,100.,0.,0.,0.,1.])
t=np.eye(4)
z=np.array([1.,2.,np.nan,np.inf,0.],np.float32)
out=np.zeros_like(z)
align(z,5,1,out,5,1,k,k,t)
np.testing.assert_allclose(out,[1.,2.,np.nan,np.nan,np.nan],equal_nan=True)
# The nearest point moves 2 px, the farther one 1 px. Both project to column 2.
t[0,3]=.02
align(z,5,1,out,5,1,k,k,t)
np.testing.assert_allclose(out,[np.nan,np.nan,1.,np.nan,np.nan],equal_nan=True)
print('identity, invalid range, occlusion OK')
