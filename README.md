# FSAE Straight-Line Acceleration Simulation

A MATLAB time-stepping model of a Formula SAE electric car's 75 m acceleration run. It includes longitudinal load transfer, a two-regime tire, a constant-torque / constant-power motor and traction control. I built it during onboarding for the Suspension & Vehicle Dynamics subteam at Caltech Racing.

![Simulation results](media/results.png)

## Results
| Metric | Result |
|---|---|
| 75 m acceleration time | **3.68 s** |
| 0–100 km/h | **2.46 s** |
| Speed at 75 m | **38.1 m/s (137 km/h)** |
| Peak acceleration | **1.16 g** |
| Front axle load, static → launch | **45% → 22.5%** |
| Switch from grip-limited to power-limited | **2.13 s, 24.3 m/s, 25.9 m** |
| Same run without traction control | **4.19 s** (0.5 s slower) |

### What the plots show
The run has two phases, split where the motor's available force drops below the tires' grip limit:
1. **Grip-limited (0–2.13 s).** At launch the motor could make 3,846 N, but the rear tires can only hold 3,193 N, so traction control trims motor torque to about 83%. Acceleration holds steady at 1.16 g, velocity rises in a straight line, and the front axle carries 22.5% of the weight.
2. **Power-limited (2.13 s to the finish).** The motor is at its 80 kW limit, so the force it can make falls off as P/v. Acceleration drops to about 0.74 g, and with less load transfer, weight shifts back toward the front axle.

Battery draw sits about 5% above shaft power the whole way. That's the constant motor efficiency.

## Model

### Motor
Torque is constant at the starting torque T₀ below a critical speed, and falls off as 1/RPM above it. Since P = Tω, torque proportional to 1/RPM is the same as constant power, so the switch happens at

```
ω_c = P_nom / T₀ = 80,000 / 230 = 348 rad/s  (3,321 rpm)
```

Above the 6,500 rpm rev limit, torque is zero. Motor torque becomes force at the ground through the gear ratio, drivetrain efficiency and tire radius:

```
F_motor = T · G · η_drive / r
```

### Longitudinal load transfer
Accelerating puts a pitching moment of m·a·h about the CG. Taking moments about the front contact patch (Milliken, *RCVD* Ch. 18):

```
ΔW = (h / L) · m · a
```

This load comes off the front axle and goes onto the rear. It depends only on CG height, wheelbase and acceleration, not on springs or suspension.

### Tire and grip limit
The tire has two regimes: static friction (μ_s = 1.5) up to the point of slipping, and sliding friction (μ_k = 1.2) once it breaks loose. The fastest launch keeps the tire right at the edge of slipping: F = μ_s · N_rear.

### Coupling, solved exactly
Rear load depends on acceleration, and acceleration depends on rear load. Instead of estimating the load from the previous time step's acceleration, I solved the three equations together:

```
N_r = W_r0 + (h/L)·m·a      F = μ_s·N_r      a = F/m

⇒  F_max = μ_s·W_r0 / (1 − μ_s·h/L) = 2,266 / 0.710 = 3,193 N
```

This form is exact and has no lag at launch, when there's no previous step to use. Load transfer raises the rear tires' grip by 41% over their static grip, which is why a rear-driven car benefits from it. The program also:
- stops with an error if μ_s·h/L ≥ 1, where the formula breaks down
- caps force at the wheelie limit, a = g·(%front)·L/h = 2.33 g, far above the grip limit for this car

### Traction control
```
F = min(F_motor, F_max)
```
At low speed the tires limit the force, and at high speed the motor does. `min` handles both cases. With traction control off, the tires spin and drop to sliding friction (2,361 N), so the run takes **4.19 s instead of 3.68 s**. More torque made the car slower.

### Integration
Forward (explicit) Euler with dt = 1 ms. Each new value uses only values from the current step:

```
a_k     = F_k / m
v_k+1   = v_k + a_k·Δt
x_k+1   = x_k + v_k·Δt
```

The run takes 3,682 steps. Arrays are preallocated, and the loop stops at the track length, a target speed or a 20 s safety limit.

## Inputs
Typical values for an FSAE electric car, not Caltech Racing's actual numbers.

| Parameter | Value | Why |
|---|---|---|
| Motor starting torque | 230 N·m | EMRAX 228-class motor |
| Motor nominal power | 80 kW | FSAE electric power limit |
| Motor efficiency | 0.95 | |
| Gear ratio | 3.5 : 1 | |
| Drivetrain efficiency | 0.97 | Chain/gear losses |
| Rev limit | 6,500 rpm | |
| Tire static / sliding μ | 1.5 / 1.2 | Warm racing slicks |
| Tire diameter | 0.406 m | 16 in tires |
| Total mass | 280 kg | ~210 kg car + 70 kg driver |
| Static front weight | 45% | Rear-biased |
| CG height | 0.30 m | |
| Wheelbase | 1.55 m | FSAE minimum is 1,525 mm |
| Time step | 1 ms | See validation below |

Gear ratio, efficiencies, rev limit and sliding μ go beyond the required inputs. The physics can't be computed without them: you can't turn motor torque into force at the tire without the gear ratio, for example.

## Run it
```matlab
accel_sim      % parameters are at the top of accel_sim.m
```
It prints a summary, saves every time-based value to `accel_results.csv`, and plots position, velocity, acceleration, front weight %, motor and battery power, and motor force against the grip limit. Set `targetSpeed = 27.8` to time 0–100 km/h instead of 75 m.

## Validation and sensitivity
Each row changes one parameter from the defaults (3.681 s):

| Change | 75 m time | What it shows |
|---|---|---|
| dt = 0.01 s | 3.690 s | A 10× bigger step only adds 9 ms |
| dt = 0.0001 s | 3.681 s | A 10× smaller step gives the same answer, so 1 ms is accurate enough |
| Traction control off | 4.187 s | Spinning tires drop to sliding μ |
| μ_s = 1.2 | 4.219 s | Grip-limited until 3.90 s: tire grip sets launch performance |
| h_cg = 0.40 m | 3.491 s | A higher CG moves more load onto the driven wheels |
| h_cg = 0.25 m | 3.782 s | A lower CG is slower in a straight line, but better in corners |
| Static front weight 50% | 3.830 s | Less static load on the driven wheels |
| Gear ratio 3.0 | 3.681 s | No change: launch force (3,297 N) still beats grip |
| Gear ratio 4.0 | 3.705 s | Hits the rev limit at 34.5 m/s, before the finish |

The CG result is the most interesting. In a straight line, a higher CG is faster here because it moves more load onto the driven rear wheels. A real car still keeps its CG low because a high CG hurts cornering through lateral load transfer.

## Limitations and next steps
- No aerodynamic drag or downforce, rolling resistance, or wheel and drivetrain inertia. Drag would mostly slow the car near the end of the run.
- Rigid chassis: no pitch or suspension dynamics.
- Two-regime tire. A next step is a slip-ratio tire model (e.g. Pacejka), and adding downforce, which would make the grip limit grow with speed.

## Notes
I built the program step by step from an AI-assisted guide and checked each stage against hand calculations: static rear load, launch force, grip limit and the force at 30 m/s.

## References
- W. F. Milliken & D. L. Milliken, *Race Car Vehicle Dynamics*, SAE, Ch. 18
- C. Smith, *Tune to Win*
