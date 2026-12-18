import numpy as np
from bravo7.fk import fk_frames
from bravo7.dh_params import N_JOINTS

def jacobian(q):
    frames= fk_frames(q) # [T_0^0, T_1^0, ..., T_6^0]
    #Initialize Jacobian
    J = np.zeros((6, N_JOINTS))
    # TCP position: 4th column of T_6^0, without the last row
    o_6=frames[N_JOINTS][:3, 3]          
    for i in range(N_JOINTS):
        # Column i is joint J_(i+1)
        #z_i, o_i here are z_{i-1}, o_{i-1} in the report (indices start at 0)
        T_i = frames[i]
        # 3rd column, without the last row
        z_i = T_i[:3, 2]
        # 4th column, without the last row
        o_i = T_i[:3, 3]
        # z_i x (o_6 - o_i)
        J[:3, i] = np.cross(z_i, o_6 - o_i) 
        #z_i
        J[3:, i] = z_i 
    return J

