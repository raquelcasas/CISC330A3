# AI Declaration

**Hugh**

I came up with the ideas for my work on Assignment 3 and decided how to approach it.

I used AI to help turn those ideas into Python code, clean up my write-up, and create graphs that show the results of my work.

**Example prompts for this work**

1. “Help me implement `detect_peaks` and `associate_markers` in Python. Estimate each MRI peak center using $\hat{u}=\frac{\sum_k u_k w_k}{\sum_k w_k}$ over samples within ±5 mm of the peak, where $u_k$ is the sample position and $w_k=\max(S_k-b,0)$ is the smoothed signal $S_k$ above the median baseline $b$, clipped at zero. Build candidate 3D marker positions from the X, Y and Z peak centers. Compare their pairwise distances $d_{ij}=\lVert\mathbf{p}_i-\mathbf{p}_j\rVert_2$ with the known distances between M1, M2 and M3. Allow multiple markers to share a peak and use the peak areas to help rank the candidate matches.”
2. “Help me implement `inverse_kinematics` for each phantom target $(x,y,z)$. For the 45° needle, use $r=\sqrt{x^2+y^2}$ for the radial distance, $\theta=\operatorname{atan2}(x,-y)$ for the shaft rotation, $s=r/\sin(45^\circ)$ for the insertion distance, and $t=z-s\cos(45^\circ)$ for the shaft translation. Report the rotation in degrees. Use `forward_tip` to check the result with $\mathbf{p}_{\mathrm{tip}}=R_z(\theta)(0,-s\sin(45^\circ),s\cos(45^\circ))^\top+(0,0,t)^\top$ and report the tip error $\lVert\mathbf{p}_{\mathrm{tip}}-\mathbf{p}_{\mathrm{target}}\rVert_2$ in millimetres.”
3. “Help me clean up the write-up and make the figures in Matplotlib. For the four MRI scans, plot the raw and smoothed X, Y and Z signals with the detected marker peaks labeled and the predicted coordinates marked. For the phantom, make a four-panel 3D figure for home and T1–T3. Plot the shaft markers after rotation and translation using $\mathbf{p}'_i=R_z(\theta)\mathbf{p}_{i,\mathrm{home}}+(0,0,t)^\top$ and show the calculated tip and target for each insertion.”
