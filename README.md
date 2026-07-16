# 3-DOF-Quanser-Helicopter-Modelling-and-Control
MATLAB-based modelling and control of a 3-DOF Quanser helicopter using PI–Lead controllers, cascaded PID control, and LQR–LQE dynamic output feedback with actuator saturation and sensor-noise simulations.


This project develops and evaluates control systems for the roll, pitch, and travel axes of a three-degree-of-freedom Quanser helicopter.

The nonlinear equations of motion are linearised around the helicopter’s hover operating condition. Motor dynamics and the physical parameters of the helicopter are then used to construct transfer-function and state-space models in MATLAB.

The project combines classical and modern control approaches to investigate tracking performance, stability, robustness, actuator constraints, and sensor-noise rejection.
**Roll Axis Control**

The roll axis is controlled using a classical PI–Lead controller.

The integral action improves low-frequency tracking and rejects constant disturbances, while the lead compensator increases the phase margin and improves transient stability. A first-order reference pre-filter is applied to smooth the reference input and prevent excessive control voltage.

**The roll controller is evaluated using:**

Controller and open-loop Bode plots

Phase-margin analysis

Tracking error at 1 rad/s

Closed-loop response to a 20° command

Control-voltage verification

Stability tests across the specified roll-damping range


**Pitch Axis Control**

A separate PI–Lead controller is designed for the pitch axis using the linearised pitch dynamics and collective motor model.

The controller provides integral action for accurate reference tracking and phase-lead compensation for improved robustness. A reference pre-filter reduces aggressive transient behaviour and ensures that the collective motor voltage remains within the ±5 V actuator limit.

The pitch controller is tested for the minimum and maximum specified pitch-damping values.

**Travel Axis Control**

The travel axis is controlled through a cascaded architecture.

The outer travel controller generates a desired roll-angle command, which is followed by the previously designed inner roll-control loop. The effective travel plant therefore combines the closed-loop roll dynamics with the physical travel-axis model.

A PID controller with a filtered derivative term is used to stabilise this augmented plant. Integral action eliminates travel drift, while derivative action introduces damping and reduces oscillation.

**Dynamic Output Feedback Pitch Control**

A modern Dynamic Output Feedback controller is also developed for the pitch axis by combining:

Linear Quadratic Regulator

Linear Quadratic Estimator

Kalman state estimation

Reference feed-forward scaling

State-space motor and pitch dynamics


The LQR calculates the control action from estimated internal states, while the LQE reconstructs unmeasured variables such as motor speed and pitch rate from the noisy pitch-angle measurement.

The simulation includes Gaussian sensor noise and explicit control-voltage saturation. Both noiseless and noisy responses are compared to evaluate the estimator’s filtering capability and the controller’s robustness.

**Design Requirements**

The control systems are designed and evaluated according to the following requirements:

Tracking error below 10% at frequencies up to 1 rad/s,

Phase margin greater than 20°,

Stable operation across uncertain damping values,

Motor voltage maintained within ±5 V,

Accurate roll, pitch, and travel reference tracking,

Robust behaviour under sensor noise,

Safe and stable transient responses,

**Technologies and Methods:**
MATLAB,

Control System Toolbox,

Transfer-function modelling,

State-space modelling,

PI and Lead compensation,

Cascaded PID control,

Linear Quadratic Regulator,

Linear Quadratic Estimator,

Kalman filtering,

Bode and stability-margin analysis,

Actuator-saturation simulation,

Sensor-noise simulation

This project demonstrates a complete control-engineering workflow, from nonlinear modelling and linearisation to classical controller design, optimal state feedback, state estimation, simulation, and robustness verification.
