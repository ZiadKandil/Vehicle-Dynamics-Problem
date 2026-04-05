# Vehicle Dynamics Problem

## Objective
Calculate the total time in seconds it takes a vehicle to travel 400 meters starting from rest, considering engine power, traction limits, aerodynamic drag, downforce, rolling resistance, and gear shift durations.

## Mathematical Formulation

The vehicle's motion is governed by the following equation of motion:

$$m \frac{dv}{dt} = \min\left(\frac{P}{v}, F_{traction}\right) - \frac{1}{2}\rho C_d A v^2 - C_r m g$$

Where the forces are defined as:
*   **Aerodynamic Drag:** $F_{drag} = \frac{1}{2}\rho C_d A v^2$
*   **Rolling Resistance:** $F_{roll} = C_r m g$
*   **Normal Force (with Downforce):** $N = mg + 0.5 \rho C_l A v^2$
*   **Friction Coefficient:** $\mu = 1.1 - 0.008v^2 + 0.0003v^3$
*   **Traction Limit:** $F_{traction} = \mu N$

### System Parameters
*   **Mass ($m$):** 1500 kg
*   **Engine Power ($P$):** 150,000 W
*   **Air Density ($\rho$):** 1.225 kg/m³
*   **Drag Coefficient ($C_d$):** 0.32
*   **Lift (Downward) Coefficient ($C_l$):** 1.5
*   **Frontal Area ($A$):** 2.2 m²
*   **Rolling Resistance ($C_r$):** 0.015
*   **Gravity ($g$):** 9.81 m/s²

## Gear Shifts
During gear shifts, the engine is disconnected from the drivetrain, meaning the applied engine power becomes zero ($P = 0$) for the duration of the shift.

*   **Shift 1:** Triggered when velocity reaches **15 m/s**
*   **Shift 2:** Triggered when velocity reaches **28 m/s**
*   **Shift Duration:** **0.4 seconds** per shift

## Numerical Methods

1.  **Time Integration:**
    *   Use the **4th-order Runge-Kutta (RK4)** method to integrate acceleration to velocity, and velocity to distance.
    *   **Time Step ($\Delta t$):** 0.08 seconds.

2.  **Tracking Shift Triggers / Distances:**
    *   Use the **Newton-Raphson method** with a tolerance of $10^{-10}$ to precisely locate the exact time when velocity triggers (15 m/s and 28 m/s) and the target distance (400 m) are reached.

3.  **Precision and Formatting:**
    *   All intermediate computations must use **IEEE 754 double-precision arithmetic**.
    *   The final computed time should be rounded to **2 decimal places** using the **Round-Half-to-Even** rule.