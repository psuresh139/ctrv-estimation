# Model and controller derivations

These equations describe the current implementation at commit `355d784`. They distinguish exact algebra from numerical integration and uncertainty approximations. Symbols: h=0.1 s; r=yaw rate; psi=body heading; a and delta=actuator states in the vehicle model. Vectors below use the ordering in the code, not a generic textbook ordering.

## Controlled CTRV

State z=[x,y,v,psi,r], command u=[a_c,alpha_c]. Within a constant-command step,

$$v(t)=v_0+a_ct,\quad r(t)=r_0+\alpha_ct,\quad \psi(t)=\psi_0+r_0t+\tfrac12\alpha_ct^2.$$

Thus

$$p_{k+1}=p_k+\int_0^{T}(v_0+a_ct)[\cos\psi(t),\sin\psi(t)]^Tdt.$$

T=h except when braking reaches zero early, when T=min(h,−v_0/a_c), bounded below by zero. Position is evaluated by eight-point Gauss–Legendre quadrature; speed is projected nonnegative, while yaw rate and heading continue their full-h updates. This avoids divisions by r near straight motion. The analytical uncontrolled CTRV limit at r→0 gives displacement hv[cos psi,sin psi]. Controlled A=∂f/∂z and B=∂f/∂u use centered differences with wrapped heading differences. Bounds introduce nonsmooth points, so these are local linearizations.

## Historical process covariance

Let e=[cos psi,sin psi] and n=[−sin psi,cos psi]. The continuous white longitudinal acceleration approximation gives

$$Q_{pp}=q_a\frac{h^3}{3}ee^T+0.1q_a\frac{h^3}{3}nn^T,\quad Q_{pv}=q_a\frac{h^2}{2}e,\quad Q_{vv}=q_ah.$$

The heading/yaw-rate integration chain gives

$$Q_{\psi r}=q_\alpha\begin{bmatrix}h^3/3&h^2/2\\h^2/2&h\end{bmatrix}.$$

All other couplings are omitted. The 10% lateral term is an explicit model heuristic. Heading-speed uncertainty coupling through a turn is not exactly discretized. Positive semidefiniteness, rather than full rank, is the required covariance property.

## Reference geometry and timing

For spline position p(s), tangent heading is atan2(y′,x′), and signed curvature is

$$\kappa(s)=\frac{x'y''-y'x''}{(x'^2+y'^2)^{3/2}},\quad d\ell=\|p'(s)\|ds.$$

Geometric speed ceilings include lateral acceleration sqrt(a_lat,max/|kappa|), yaw-rate r_max/|kappa|, and configured segment ceilings. Steering geometry must satisfy |atan(L kappa)|≤delta_max. Forward/backward passes enforce

$$v_{i+1}^2\le v_i^2+2a_{max}\Delta\ell,\qquad v_i^2\le v_{i+1}^2+2b_{max}\Delta\ell.$$

Timing integrates actual spline arc length. Additional global dilation reduces sampled yaw acceleration and steering-rate demand. Feedforward comes from the final reference; clipping feedforward independently would invalidate that reference. Sampled one-step defects are checked, not assumed zero.

## Synthetic vehicle force model

State z=[x,y,vx,psi,r,vy,a,delta], demands u=[a_cmd,delta_cmd]. Set L=lf+lr. Static loads are Fzf=mg lr/L and Fzr=mg lf/L. Longitudinal demands ma are split in the same proportions and clipped to ±mu Fz at each axle. Braking force is suppressed at stationary forward speed.

With v_eps=sqrt(max(vx,0)^2+epsilon^2), slip angles are

$$\alpha_f=\delta-\operatorname{atan2}(v_y+l_fr,v_\epsilon),\qquad
\alpha_r=-\operatorname{atan2}(v_y-l_rr,v_\epsilon).$$

The available lateral force and its smooth saturation are

$$F_{y,avail}=\sqrt{\max(0,(\mu F_z)^2-F_x^2)},\qquad
F_y=\eta F_{y,avail}\tanh(C\alpha/\max(F_{y,avail},10^{-9})).$$

Here eta is axle contact speed divided by its epsilon-regularized magnitude. Consequently sqrt(Fx²+Fy²)≤mu Fz at each axle. This is a synthetic combined-force envelope, not a fitted tire law. Low-speed regularization acts inside forces rather than blending arbitrary kinematic accelerations.

Front forces are rotated by delta into the body frame:

$$F_X=F_{xf}\cos\delta-F_{yf}\sin\delta+F_{xr},\quad
F_Y=F_{yf}\cos\delta+F_{xf}\sin\delta+F_{yr}.$$

Away from the forward-only boundary,

$$\dot v_x=F_X/m-c_dv_x|v_x|/m+rv_y,\quad
\dot v_y=F_Y/m-rv_x,$$
$$\dot r=[l_f(F_{yf}\cos\delta+F_{xf}\sin\delta)-l_rF_{yr}]/I_z,$$
$$\dot x=v_x\cos\psi-v_y\sin\psi,\quad
\dot y=v_x\sin\psi+v_y\cos\psi,\quad\dot\psi=r.$$

The rotating-frame correction matters: physical body acceleration is [dot(vx)−r vy, dot(vy)+r vx], not simply [dot(vx),dot(vy)]. Speed is hypot(vx,vy). At rest the implementation also suppresses negative forward derivatives and projects vx≥0; this is a boundary approximation.

Actuators obey

$$\dot a=\operatorname{clip}((\operatorname{clip}(a_{cmd},-5,3)-a)/\tau_a,-j_{max},j_{max}),$$
$$\dot\delta=\operatorname{clip}((\operatorname{clip}(\delta_{cmd},-\delta_{max},\delta_{max})-\delta)/\tau_\delta,-\dot\delta_{max},\dot\delta_{max}).$$

RK4 substeps are at most 0.01 s, with actuator support and forward-speed projection applied at substeps. No reverse driving, load transfer, suspension or wheel rotation is modeled.

## Estimator equations

Both families use predictor mean mu− and covariance P−. GPS/heading observations are state selectors H with wrapped heading innovation. With e=y−H mu−,

$$S=HP^-H^T+R,\quad K=P^-H^TS^{-1},\quad \mu^+=\mu^-+Ke.$$

Joseph covariance is

$$P^+=(I-KH)P^-(I-KH)^T+KRK^T.$$

NIS=eᵀS⁻¹e is gated against the 99th chi-square percentile for the available measurement dimension. Rejected observations stay in diagnostics; absent observations do not become zeros. NEES=e_stateᵀP⁻¹e_state has target dimension 5 or 8; normalized NEES divides by that dimension. UKF angular means use local wrapped offsets from a central anchor. Numerical vehicle covariance reconstruction symmetrizes and floors eigenvalues relative to matrix scale; that does not make an inconsistent estimator statistically correct.

## Why linearized command covariance fails near bounds

For vehicle command noise w~N(0,Sigma_u), Sigma_u=diag(q_a,q_delta)/h, the old process approximation is

$$Q_{lin}=B\Sigma_u B^T+hD.$$

The actual plant applies the disturbance through clipping, lag, jerk limits and tire saturation. Its transition is f(z,u+w), not f(z,u)+Bw for large w. Therefore E[f(z,u+w)] generally differs from f(z,u), especially near asymmetric command bounds. In the 18 diagnostic snapshots, mean actuator variance was 2.174 under this approximation versus 0.580 under sampling.

For a scalar Gaussian Y~N(mu,sigma²), equal backoff m=z_c sigma produces allowed nominal means [lo+m,hi−m]. For lo=−5 and hi=3, this interval is empty if m>4. With a shared slack s,

$$Y_0\le hi-m+s,\qquad Y_0\ge lo+m-s.$$

The minimum slack is at least m−4 and is minimized at Y_0=(lo+hi)/2=−1. Thus slack minimization can prefer braking. This algebra illustrates the mechanism; the full controller also has dynamics, input/tracking costs and other constraints.

## Bounded command moments

The 9×9 Gauss–Hermite rule uses standard-normal transformed nodes w_j and positive weights W_j summing to one. For each node,

$$d_j=f(z,u+w_j)-f(z,u),\quad b=\sum_jW_jd_j,$$
$$Q_{bounded}=\sum_jW_j(d_j-b)(d_j-b)^T+hD.$$

Heading differences are wrapped locally. The nonlinear vehicle map applies actual command clipping. Filters add b to the predicted mean and use Q_bounded rather than Q_lin. In EKF, P−≈A P Aᵀ+Q_bounded; UKF propagates state sigma points and adds conditional command covariance and mean shift evaluated at the nominal prior state.

This is conditional quadrature, not augmented joint state/noise integration. The sampled snapshot mean-shift MAE is 0.0136 m/s²; bounded variance averages 0.542 versus sampled 0.580. Quadrature is approximate, especially at saturation discontinuities. Zero noise produces zero command shift/covariance; separate diffusion remains if configured.

## LQR and MPC

At reference X_i,U_i, local deviation dynamics are

$$e_{i+1}=A_ie_i+B_i d_i+c_i,\quad c_i=f(X_i,U_i)-X_{i+1}.$$

Heading components use a continuous local chart. The affine defect c_i preserves reference/model inconsistency rather than pretending the reference is an exact trajectory. Finite-horizon LQR uses

$$K_i=(R+B_i^TS_{i+1}B_i)^{-1}B_i^TS_{i+1}A_i,$$
$$S_i=Q+A_i^TS_{i+1}(A_i-B_iK_i),\quad u_i=U_i-K_ie_i.$$

MPC minimizes tracking/input deviations, actual input changes, terminal error and slack:

$$J=\sum_i(e_i^TQe_i+d_i^TRd_i+\Delta u_i^TW\Delta u_i)+e_N^T(10Q)e_N+
\sum_{i,j}(10000s_{ij}^2+1000s_{ij}).$$

Historical Q=diag(25,25,2,25,12), R=diag(5,50), W=diag(0.5,5). Vehicle Q appends (2,0.1,1), R=diag(1,50), W=diag(0.5,50). The controls differ physically, so weights are not interchangeable. Horizon is 20 steps. Inputs are hard bounded; envelope slack is dimensionless after dividing by each configured limit.

Vehicle envelope quantities are speed, yaw rate, body lateral acceleration, actuator steering, body longitudinal acceleration, yaw acceleration, steering rate and local corridor offset. Steering angle/rate margins are zero because the actuator map enforces those supports. The nonnegative speed lower side is not tightened. Other constraint approximations remain local.

OSQP uses tolerances 1e−5 and at most 4000 iterations. Vehicle rho adaptation occurs at fixed 50-iteration intervals, independent of wall-clock stopping. Vehicle objective scaling and dimensionless variables improve conditioning without changing the mathematical objective. Only finite solved commands within actuator tolerance are accepted; bounded model-consistent LQR handles rejection/failure. Missing OSQP raises an installation error.

## Gaussian and quantile constraint backoffs

Open-loop covariance prediction is P_(i+1)=A_iP_iA_iᵀ+Q_i. For local gradient g and configured scale L_j, Gaussian normalized backoff is z_c sqrt(gP gᵀ)/L_j. This is a marginal approximation. Future filter measurements and closed-loop tracking uncertainty are not explicitly modeled.

Bounded acceleration prediction uses 512 fixed Sobol normal samples of forecast state mean/covariance. Samples are projected onto forward-speed and actuator support, and physical longitudinal acceleration is evaluated through tire forces. Let q_lo and q_hi be its 0.01 and 0.99 quantiles, and a_ref the nominal reference acceleration. The normalized side backoffs are

$$m_{upper}=(q_{hi}-a_{ref})/L_a,\qquad m_{lower}=(a_{ref}-q_{lo})/L_a.$$

The resulting local constraints, before normalization, are

$$q_{hi}+g e\le a_{max}+L_as,\qquad q_{lo}+g e\ge a_{min}-L_as.$$

Backoffs need not be symmetric: mean shifts matter. Empty acceleration intervals remain reported. Confidence is not silently lowered, and covariance is not capped to force feasibility. Tracking dynamics remain nominal; the covariance mean forecast separately propagates b via mean_error_(i+1)=A_i mean_error_i+b_i.

These quantiles are reference-local projected-Gaussian approximations, not calibrated intervals for the executed next state. A 0.99 upper and 0.01 lower quantile nominally cover 98% centrally, not 99% jointly. Soft slack, shared uncertainty and nonlinear deviations prevent a safety guarantee.

## Uncertainty speed governor

For lateral position standard deviation sigma_n and heading standard deviation sigma_psi,

$$v_{unc}=\max(v_{min},v_{nom}/\sqrt{1+(\sigma_n/2)^2+(\sigma_\psi/0.15)^2}),$$
$$v_{friction}=\sqrt{0.8\mu g/\max(|\kappa|,10^{-8})},\quad
v_{cap}=\min(v_{nom},v_{unc},v_{friction}).$$

The floor does not override nominal/friction ceilings. This is a heuristic risk governor. The reference advances by estimated path progress, is locally retimed, and includes actuator lag feedforward; future friction changes are not supplied as an oracle. Body heading used in sigma_n is an approximation when sideslip is appreciable.

## Metrics and reproducibility

Cross-track RMSE=sqrt(mean(distance_to_reference_polyline²)). Completion requires true final progress≥0.98 and endpoint distance≤5 m. Strict success also requires zero sampled physical-envelope violations. Vehicle policies may end at different times, so percent-of-step violations have different exposure; add severity/distance measures before claiming safety improvement.

Per-seed paired differences are new−baseline. Bootstrap intervals resample seed-level differences with a fixed seed; failed executions remain in completion/success denominators, while numeric differences explicitly count valid pairs. Shared RNG streams preserve underlying draws, not identical realized state noise after trajectories diverge.

## UKF sigma points and vehicle reference details

For state dimension n, lambda=alpha²(n+kappa)−n. Sigma points are mu and mu±columns(sqrt((n+lambda)P)). Mean weights are W0=lambda/(n+lambda) and Wi=1/[2(n+lambda)]; covariance central weight adds 1−alpha²+beta. Vehicle uses n=8, alpha=0.2, beta=2, kappa=0; the historical parameter class defaults to alpha=0.1. Negative central weights are allowed by the unscented construction and differ from positive quadrature weights for command noise. Heading means and differences are computed in the local angle chart.

The initial vehicle path solves a local steady-cornering equilibrium with zero longitudinal/lateral/yaw-rate derivatives, accounting for sideslip beta=atan2(vy,vx) and body heading=travel heading−beta. The rolling reference uses an approximate inverse saturated tire law: alpha≈F_available/C × atanh(clipped(F_desired/F_available)), then reconstructs vy and steering from slip geometry. Desired longitudinal acceleration uses v dv/ds and drag/force-rotation corrections. Actuator demand feedforward adds tau × finite differences of actuator references. These demands and actuator states are clipped in the vehicle reference; the local affine defect carries remaining inconsistency. The historical CTRV reference instead retimes to avoid independently clipped feedforward. Neither reference family proves feasibility between all continuous-time samples.
