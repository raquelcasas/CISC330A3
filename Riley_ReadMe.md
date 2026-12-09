# Robot Kinematics and Needle Calibration

## 1. Forward and Inverse Kinematics

The MRI-guided robot has three decoupled degrees of freedom: longitudinal translation along the robot's Z-axis, rotation about the Z-axis, and needle insertion. The needle has a fixed nominal angle of $\alpha=45^\circ$ relative to the robot's central axis. The objective is to determine the needle-tip position from a given joint configuration (forward kinematics), and conversely, determine the required joint configuration for a desired target (inverse kinematics).

### Forward Kinematics

The derivation and diagram for the foward and inverse kinematics can be seen below:
![kinematics diagram](Robot_Kinematics/kinematics.jpeg)

![kinematics derivation](Robot_Kinematics/kinematics_derivation.jpeg)


### Inverse Kinematics
These equations provide an analytical inverse solution without requiring numerical optimization. For targets directly along the robot's Z-axis $(x=y=0)$, insertion and rotation are not uniquely identifiable. The implementation handles this special case by setting insertion and rotation to zero and assigning the target's Z-coordinate to translation.

### Ground-Truth Validation

Three configurations were constructed and calculated independently using the derived equations to verify the implementation. The configurations satisfy the calculated workspace limits and their resulting target positions lie within the assumed prostate sphere, centred at (0,-55,0) mm with a radius of 30 mm.

Case 1: Pure translation

$$
(t,\theta,d)=(-60,0^\circ,55\sqrt{2})
$$

$$
\mathbf{p}_{tip}=
\begin{bmatrix}
0\ -55\ -5
\end{bmatrix}
\text{ mm}
$$

This case isolates the translation joint while keeping rotation and insertion fixed relative to the reference configuration.

Case 2: Pure rotation

$$
(t,\theta,d)=(-55,30^\circ,55\sqrt{2})
$$

$$
\mathbf{p}_{tip}=
\begin{bmatrix}
27.5\
-\frac{55\sqrt{3}}{2}\
0
\end{bmatrix}
\text{ mm}
$$

$$
\mathbf{p}_{tip}=
(27.500,-47.631,0.000)\text{ mm}
$$

This case isolates rotation while keeping translation and insertion unchanged.

Case 3: Combined motion

$$
(t,\theta,d)=(-60,-20^\circ,80)
$$

$$
\mathbf{p}_{tip}=
\begin{bmatrix}
\frac{80\sin(-20^\circ)}{\sqrt{2}}\
-\frac{80\cos(20^\circ)}{\sqrt{2}}\
-60+\frac{80}{\sqrt{2}}
\end{bmatrix}
$$

$$
\mathbf{p}_{tip}=
(-19.348,-53.157,-3.431)\text{ mm}
$$

This case tests the simultaneous effects of translation, rotation, and insertion.

The software implements both forward and inverse kinematics and evaluates all three configurations.

### Output
I recovered all three joint configurations. The forward-kinematics errors were 0, 0, and $3.553\times10^{-15}$ mm, respectively.


## 2. Needle Calibration
Given the quadratic relationship between insertion depth and lateral deflection:

$$\delta(d)=0.001d^2$$

where $d$ is insertion depth in millimetres and $\delta$ is lateral displacement in millimetres, both the central needle angle and the deflection coefficient can be estimated from simulated MRI observations of tracking markers M1-M4.

### Calibration Motion Sequence

Three tracking markers (M1–M3) are rigidly attached to the robot and define its coordinate frame, while M4 is attached to the needle tip. The calibration sequence samples insertion depths from 0 to 50 mm in 5 mm increments. This is repeated at four robot configurations:

| Configuration | Translation (mm) | Robot rotation |
| ------------- | ---------------: | -------------: |
| 1             |                0 |             0° |
| 2             |                0 |            90° |
| 3             |               10 |           180° |
| 4             |              −10 |           270° |

This produces 44 observations (11 insertion depths across four configurations).

During insertion, the needle completes one full revolution for every 5 mm of forward motion. Its cumulative rotation is therefore:

$$
\phi(d)=360^\circ\frac{d}{5}
$$

The simulation models this rotation separately from the robot's axial rotation joint. The lateral deflection direction rotates around the ideal needle trajectory, producing a progressively widening helical cone. At the standard measurement intervals, the needle returns to its initial rotational phase after each complete revolution.


### Marker-Frame Registration

Since the robot is translated and rotated during calibration, M4 observations must first be transformed from the MRI frame into the home robot frame. This is accomplished using M1–M3.

Let the three reference marker coordinates in the robot frame be $\mathbf{M}_1,\mathbf{M}_2,\mathbf{M}_3$. An orthonormal basis is constructed:

$$
\mathbf{i}=
\frac{\mathbf{M}_2-\mathbf{M}_1}
{\|\mathbf{M}_2-\mathbf{M}_1\|}
$$

$$
\mathbf{k}=
\frac{\mathbf{i}\times(\mathbf{M}_3-\mathbf{M}_1)}
{\|\mathbf{i}\times(\mathbf{M}_3-\mathbf{M}_1)\|}
$$

$$
\mathbf{j}=\mathbf{k}\times\mathbf{i}
$$

The reference basis is assembled as:

$$
B_{ref}=[\mathbf{i}_{ref}\ \mathbf{j}_{ref}\ \mathbf{k}_{ref}]
$$

The same procedure is applied to the observed MRI marker coordinates to obtain $B_{obs}$. The corresponding centroids are denoted by $\mathbf{c}_{ref}$ and $\mathbf{c}_{obs}$.

The rigid transformation from robot coordinates to MRI coordinates is:

$$
R=B_{obs}B_{ref}^{T}
$$

$$
\mathbf{t}=\mathbf{c}_{obs}-R\mathbf{c}_{ref}
$$

The inverse transformation is then used to register the observed markers back into the robot frame:

$$
\boxed{
\mathbf{p}_{robot}=R^T(\mathbf{p}_{MRI}-\mathbf{t})
}
$$

This registration removes the effects of robot translation and rotation, allowing M4 displacement to be evaluated consistently across all calibration configurations.

### Central Needle Angle Estimation

After registration, the needle-tip displacement relative to its exit point is:

$$
\Delta\mathbf{p}i=
\mathbf{p}{M4,i}-\mathbf{p}_{exit}
$$

The ideal central needle direction is:

$$
\mathbf{u}=
\begin{bmatrix}
0\
-\sin\alpha\
\cos\alpha
\end{bmatrix}
$$

The observed displacement consists of the ideal displacement along the needle trajectory and a lateral deflection component:

$$
\Delta\mathbf{p}_i=d_i\mathbf{u}+\mathbf{r}_i
$$

Since the lateral deflection is perpendicular to the ideal needle trajectory:

$$
\mathbf{r}_i\cdot\mathbf{u}=0
$$

Taking the dot product of the observed displacement with the ideal direction therefore eliminates the lateral deflection:

$$
\Delta\mathbf{p}_i\cdot\mathbf{u}=d_i
$$

Expanding the Y and Z components gives:

$$
- \Delta y_i\sin\alpha+
\Delta z_i\cos\alpha=d_i
$$

Defining $q_1=\sin\alpha$ and $q_2=\cos\alpha$, this can be expressed as a linear least-squares system:

$$
\begin{bmatrix}
d_1 \\ d_2 \\ \vdots \\ d_N
\end{bmatrix}
$$

The system is solved using least squares, and the resulting vector is normalized to obtain the sine and cosine of the estimated angle.

The central needle angle is then calculated as:

$$
\boxed{
\hat{\alpha}=\operatorname{atan2}(q_1,q_2)
}
$$

This approach estimates the central trajectory independently of the instantaneous direction of lateral deflection, since any displacement perpendicular to the central needle direction is eliminated through the dot product.



### Lateral Deflection Estimation

Once the central needle direction has been estimated, the ideal straight-line trajectory is reconstructed:

$$
\mathbf{p}_{ideal}(d_i)=d_i
\begin{bmatrix}
0 \ -\sin\hat{\alpha} \ \cos\hat{\alpha}
\end{bmatrix}
$$

The residual displacement from the ideal trajectory is:

$$
\mathbf{r}_i=
\Delta\mathbf{p}i-\mathbf{p}_{ideal}(d_i)
$$

To isolate the component perpendicular to the central trajectory, any residual projection along the needle direction is removed:

$$
\mathbf{r}_{\perp,i}=
\mathbf{r}_i-
(\mathbf{r}_i\cdot\mathbf{u})\mathbf{u}
$$

The lateral deflection magnitude is:

$$
\boxed{
\delta_i=|\mathbf{r}_{\perp,i}|
}
$$

The deflection coefficient is then estimated by fitting the prescribed quadratic model:

$$
\delta_i=cd_i^2
$$

Using least-squares minimization:

$$
J(c)=\sum_i(\delta_i-cd_i^2)^2
$$

Differentiating and setting the result equal to zero gives:

$$
\frac{dJ}{dc}
=-2\sum_i d_i^2(\delta_i-cd_i^2)=0
$$

Therefore, the estimated coefficient is:

$$
\boxed{
\hat{c}=
\frac{\sum_i d_i^2\delta_i}
{\sum_i d_i^4}
}
$$

The fitted deflection relationship is consequently:

$$
\hat{\delta}(d)=\hat{c}d^2
$$



### Simulation and Validation

The simulation generates MRI-frame positions for M1–M4 at every calibration configuration. M1–M3 undergo the same rigid transformation as the robot, while M4 additionally moves along the needle trajectory with the prescribed quadratic deflection.

For this simulation, the initial lateral deflection direction is assumed to be robot +X, perpendicular to the ideal needle trajectory. The direction rotates around the central needle axis according to the prescribed insertion-dependent rotation.

The estimated central angle and deflection coefficient are compared against the known ground truth values:

$$
\alpha_{GT}=45^\circ
$$

$$
c_{GT}=0.001\text{ mm}^{-1}
$$

At 50 mm insertion, the expected lateral deflection is:

$$
\delta(50)=0.001(50)^2=2.5\text{ mm}
$$

### Output
I estimated an angle of $45.000000^\circ$ (absolute error $7.105\times10^{-15}$°) and a deflection coefficient of $0.001000000$ mm$^{-1}$ (zero error). At 50 mm, I estimated 2.500000 mm of deflection, matching the ground truth.