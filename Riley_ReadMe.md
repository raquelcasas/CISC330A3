# Robot Kinematics and Needle Calibration

## 1. Forward and Inverse Kinematics

The MRI-guided robot has three decoupled degrees of freedom: longitudinal translation along the robot's Z-axis, rotation about the Z-axis, and needle insertion. The needle has a fixed nominal angle of $\alpha=45^\circ$ relative to the robot's central axis. The objective is to determine the needle-tip position from a given joint configuration (forward kinematics), and conversely, determine the required joint configuration for a desired target (inverse kinematics).

### Forward Kinematics

Starting from the home configuration, the translation stage moves the needle origin along the positive Z-axis by $t$. The needle is then oriented through an axial rotation of $\theta$, followed by insertion of distance $s$ along its fixed-angle trajectory.

Using the rotation matrices $R_z(\theta)$ and $R_x(\alpha)$, the needle direction is:


$$\mathbf{u}(\theta)=
R_z(\theta)R_x(\alpha)
\begin{bmatrix}0\\0\\1\end{bmatrix}
=
\begin{bmatrix}
\sin\theta\sin\alpha\\
-\cos\theta\sin\alpha\\
\cos\alpha
\end{bmatrix}$$

The resulting needle-tip position in the robot frame is:

$$\boxed{
\mathbf{p}_{tip}=
\begin{bmatrix}0\\0\\t\end{bmatrix}
+s\mathbf{u}(\theta)
}$$

This provides the Cartesian position of the needle tip for any given translation, rotation, and insertion setting.

### Inverse Kinematics

For a desired target $\mathbf{p}_{tip}=(x,y,z)$, the joint settings can be obtained by rearranging the forward kinematics equations:


$$s=\frac{\sqrt{x^2+y^2}}{\sin\alpha}$$

$$\theta=\operatorname{atan2}(x,-y)$$

$$t=z-s\cos\alpha$$


These equations provide an analytical inverse solution without requiring numerical optimization. For targets directly along the robot's Z-axis $(x=y=0)$, insertion and rotation are not uniquely identifiable. The implementation handles this special case by setting insertion and rotation to zero and assigning the target's Z-coordinate to translation.

### Ground-Truth Validation

Three configurations were constructed and calculated independently to verify the implementation.

| Case             | Translation (mm) | Rotation | Insertion (mm) |
| ---------------- | ---------------: | -------: | -------------: |
| Pure translation |               10 |       0° |              0 |
| Pure rotation    |                0 |      90° |             20 |
| Combined motion  |               12 |     −30° |             50 |

**Case 1 – Pure translation**


$$(t,\theta,s)=(10,0^\circ,0)$$


$$\mathbf{p}_{tip}=(0,0,10)\text{ mm}$$

**Case 2 – Pure rotation**


$$(t,\theta,s)=(0,90^\circ,20)$$


$$\mathbf{p}_{tip}=
\left(\frac{20}{\sqrt{2}},0,\frac{20}{\sqrt{2}}\right)$$


$$\mathbf{p}_{tip}=(14.142,0,14.142)\text{ mm}$$


**Case 3 – Combined motion**

$$(t,\theta,s)=(12,-30^\circ,50)$$


$$\mathbf{p}_{tip}=
\begin{bmatrix}
-50/(2\sqrt{2})\\
-50\sqrt{3}/(2\sqrt{2})\\
12+50/\sqrt{2}
\end{bmatrix}$$

$$\mathbf{p}_{tip}=(-17.678,-30.619,47.355)\text{ mm}$$

The software implements both forward and inverse kinematics and evaluates all three configurations. Numerical round-trip tests verify that applying inverse kinematics followed by forward kinematics recovers the original target within numerical precision.

## 2. Needle Calibration

The needle is manufactured from Nitinol, which can progressively bend during insertion due to imperfections in its heat treatment. The assignment specifies a quadratic relationship between insertion depth and lateral deflection:

$$\delta(d)=0.001d^2$$

where $d$ is insertion depth in millimetres and $\delta$ is lateral displacement in millimetres. The objective is to estimate both the central needle angle and the deflection coefficient from simulated MRI observations of tracking markers M1–M4.

### Calibration Motion Sequence

Three stationary tracking markers (M1–M3) define the robot coordinate frame, while M4 is attached to the needle tip. The calibration sequence samples insertion depths from 0 to 50 mm in 5 mm increments. This is repeated at four robot configurations:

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

The simulation models this rotation separately from the robot's axial rotation joint. The lateral deflection direction rotates around the ideal needle trajectory, producing a progressively widening helical cone. Measurements are taken at complete-revolution intervals, where the needle returns to its initial rotational phase.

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
\Delta\mathbf{p}_i=
\mathbf{p}_{M4,i}-\mathbf{p}_{exit}
$$

The central needle direction is estimated from the Y and Z components of the displacement measurements using least-squares fitting through the known insertion origin.

For insertion depths $d_i$, the Y and Z slopes are:

$$
m_y=\frac{\sum_i d_i\Delta y_i}{\sum_i d_i^2}
$$

$$
m_z=\frac{\sum_i d_i\Delta z_i}{\sum_i d_i^2}
$$

The estimated central needle angle is therefore:

$$
\boxed{
\hat{\alpha}=\operatorname{atan2}(-m_y,m_z)
}
$$

This estimates the angle between the central needle trajectory and the robot's positive Z-axis.

### Lateral Deflection Estimation

Once the central needle direction has been estimated, the ideal straight-line trajectory is reconstructed:

$$
\mathbf{p}_{ideal}(d_i)=d_i
\begin{bmatrix}
0\\-\sin\hat{\alpha}\\\cos\hat{\alpha}
\end{bmatrix}
$$

The component of the observed displacement perpendicular to this direction is calculated by removing its projection along the central trajectory:

$$
\mathbf{r}_i=
\Delta\mathbf{p}_i-
(\Delta\mathbf{p}_i\cdot\mathbf{u})\mathbf{u}
$$

The lateral deflection magnitude is:

$$
\delta_i=\|\mathbf{r}_i\|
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

The implementation reports the estimated values, their absolute errors, and the predicted deflection at 50 mm. A graphical comparison plots the simulated deflection measurements, the ground-truth quadratic relationship, and the fitted least-squares curve against insertion depth.

The regression tests additionally verify marker registration across all simulated robot configurations, recovery of the known needle angle and deflection coefficient, and the validity of the calibration inputs.