import numpy as np

def solve_vehicle_400m_backtracking():
    # Vehicle & Environment Parameters
    m = 1500.0          # Vehicle mass (kg)
    P = 150000.0        # Engine power (150 kW)
    rho = 1.225         # Air density (kg/m^3)
    Cd = 0.32           # Drag coefficient
    Cl = 1.5            # Lift coefficient (creates downforce)
    A = 2.2             # Frontal area (m^2)
    Cr = 0.015          # Rolling resistance coefficient
    g = 9.81            # Gravity (m/s^2)

    # Initial Conditions
    x_target = 400.0    # Stopping distance (m)
    v = 0.0             # Initial velocity (m/s)
    x = 0.0             # Initial distance (m)
    t = 0.0             # Initial time (s)
    h = 0.08            # RK4 step size (s)

    # Gear Shift Parameters
    shift_velocities = [15.0, 28.0] # Velocities to trigger shifting
    shift_duration = 0.4            # Shift Duration (s)
    
    current_gear = 1
    shifting = False
    shift_end_time = 0.0

    # Pre-Compute Traction Limits (Newton-Raphson Method)
    # Find the velocity (v_trans) where constant power matches maximum tire traction limit
    v_trans = 0.0 
    for _ in range(1000):
        N = m * g + 0.5 * rho * Cl * A * (v_trans**2)
        N_prime = rho * Cl * A * v_trans
        
        mu = 1.1 - 0.008 * (v_trans**2) + 0.0003 * (v_trans**3)
        mu_prime = -0.016 * v_trans + 0.0009 * (v_trans**2)
        
        f_val = mu * N * v_trans - P
        f_prime = (mu_prime * N + mu * N_prime) * v_trans + mu * N
        
        # Guardrails to prevent mathematical divergence
        if f_prime == 0:
            v_next = v_trans + 1.0 
        else:
            v_next = v_trans - f_val / f_prime
            
        if v_next < 0:
            v_next = v_trans * 0.5 + 0.1 
        elif abs(v_next - v_trans) > 20.0:
            v_next = v_trans + (20.0 if v_next > v_trans else -20.0)
            
        if abs(v_next - v_trans) < 1e-10:
            v_trans = v_next
            break
        v_trans = v_next

    # Calculates instantaneous acceleration
    def dv_dt(velocity, is_currently_shifting):
        
        N = m * g + 0.5 * rho * Cl * A * (velocity**2)
        
        # Engine Force Calculation
        if is_currently_shifting:
            # No power during gear shifts
            force_engine = 0.0
        elif velocity <= v_trans:
            # Traction-limited
            mu_current = 1.1 - 0.008 * (velocity**2) + 0.0003 * (velocity**3)
            force_engine = mu_current * N
        else:
            # Power-limited 
            force_engine = P / (velocity if velocity != 0 else 0.0001)
            
        # Drag Force
        force_drag = 0.5 * rho * Cd * A * (velocity**2)
        # Rolling Force
        force_rolling = Cr * m * g
        
        return (force_engine - force_drag - force_rolling) / m

    last_h_step = h
    
    # RK4 Integration Loop
    while x < x_target:
        h_step = h 
        
        # 1. Handle gear shift ending
        if shifting and (t + h_step) > shift_end_time:
            # Shrink step to the end of the shift duration
            if t < shift_end_time - 1e-10:
                h_step = shift_end_time - t
            else:
                # End of shift, return power
                shifting = False
                
        # 2. RK4 Step with State Check
        while True:
            
            kv1 = dv_dt(v, shifting)
            kx1 = v
            
            kv2 = dv_dt(v + 0.5 * h_step * kv1, shifting)
            kx2 = v + 0.5 * h_step * kv1
            
            kv3 = dv_dt(v + 0.5 * h_step * kv2, shifting)
            kx3 = v + 0.5 * h_step * kv2
            
            kv4 = dv_dt(v + h_step * kv3, shifting)
            kx4 = v + h_step * kv3

            # Potential future state
            v_next = v + (h_step / 6.0) * (kv1 + 2*kv2 + 2*kv3 + kv4)
            x_next = x + (h_step / 6.0) * (kx1 + 2*kx2 + 2*kx3 + kx4)
            
            # Check for State (Overshoot)
            if not shifting and current_gear <= len(shift_velocities):
                target_v = shift_velocities[current_gear - 1]
                
                # If we stepped over our target shift velocity
                if v < target_v and v_next > target_v + 1e-5:
                    # Throw away step and shrink h_step proportionally (Linear interpolation)
                    h_step = h_step * (target_v - v) / (v_next - v)
                    # Loop back up and recalculate the step with this smaller h_step
                    continue
            
            # Step is acceptable (either stops right on target or falls below it)
            break

        # 3. Commit Step State changes
        v_prev = v
        x_prev = x
        
        v = v_next
        x = x_next
        t += h_step
        last_h_step = h_step
        
        # 4. State Transitions Evaluator
        if not shifting and current_gear <= len(shift_velocities):
            target_v = shift_velocities[current_gear - 1]
            # If we finally reached the exact boundary, trigger shift
            if v >= target_v - 1e-5:
                shifting = True
                shift_end_time = t + shift_duration
                current_gear += 1

    # Fix the overshoot of the final 400m distance mark 
    if x > x_target:
        t = t - last_h_step + last_h_step * (x_target - x_prev) / (x - x_prev)

    return t, v

final_time, trap_speed = solve_vehicle_400m_backtracking()

print(round(final_time, 2))