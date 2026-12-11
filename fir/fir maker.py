import scipy.signal

fsmult = 64
fs = 44100*fsmult
f_x = (18000+22000)/2
df = 4000

fir = scipy.signal.firls(
    31*fsmult+1,         # filter length
    [0, f_x - df/2,
    f_x + df/2, fs/2],
    [1.0, 1.0, 0.0, 0.0],
    fs=fs
)

import numpy

plotfir.fs = fs
plotfir.plot_fir(fir, None, 'fir')

numpy.savetxt(
    r'fir-31s-64xos.txt',  
    fir
)

