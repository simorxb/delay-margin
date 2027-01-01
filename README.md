# Phase Margin vs Delay Margin - How Much Delay Can a Control Loop Take?

[![Open in MATLAB Online](https://www.mathworks.com/images/responsive/global/open-in-matlab-online.svg)](https://matlab.mathworks.com/open/github/v1?repo=simorxb/delay-margin)

## Summary
This project shows why two control loops with the same phase margin can react very differently to a time delay. It uses MATLAB and Simulink to compare two controllers on the same plant, both with a phase margin of 42°, and simulates them with three different delays in the loop. Part 2 adds the sample time of a digital controller and checks how much of the delay margin it uses.

## Project Overview
The phase margin tells how much phase the loop can lose before it becomes unstable. Time delays take phase away: sensors, networks, actuators, and the controller itself. The same delay costs more phase at a higher frequency, so a faster loop is hurt more by the same delay.

The delay margin makes this visible. It converts the phase margin into seconds, so it can be compared directly with the delay in the loop.

The Bode diagrams and the simulation results are in the slides: [Phase Margin vs Delay Margin.pdf](./Phase%20Margin%20vs%20Delay%20Margin.pdf).

### Key Features
- **Two controllers, one plant**: same phase margin, very different delay margin.
- **Delay in the loop**: Simulink model with a transport delay between controller and plant.
- **Sampled version of the loop**: discrete controller, one-sample compute delay, output hold, and any other delay.
- **Validation**: the sample time rule is checked against closed-loop poles, Simulink, and 300 random loops.

## Plant and Controllers

The plant is:

$$
G(s) = \frac{1}{s^2 + 0.5s + 1}
$$

The two controllers are:

$$
C_1(s) = \frac{4(2s + 1)}{0.2s + 1}
$$

$$
C_2(s) = \frac{14(s + 1)}{0.1s + 1}
$$

## From Phase Margin to Delay Margin

$$
D_m = \frac{P_m}{\omega_p}
$$

Where:
- $D_m$ is the delay margin in seconds.
- $P_m$ is the phase margin in radians.
- $\omega_p$ is the frequency (rad/s) at which the magnitude of $C(j\omega)G(j\omega)$ is 0 dB.

| | Controller 1 | Controller 2 |
|---|---|---|
| Phase margin | 42.2° | 42.1° |
| Frequency $\omega_p$ | 5.54 rad/s | 10.02 rad/s |
| **Delay margin** | **133 ms** | **73 ms** |

A delay $D$ in the loop leaves this phase margin:

$$
P_{left} = P_m \left(1 - \frac{D}{D_m}\right)
$$

## Results and Performance

`Run.m` simulates both loops with three delays. The phase margin left in each case is:

| Delay in the loop | Controller 1 | Controller 2 |
|---|---|---|
| 10 ms | 39° | 36° |
| 50 ms | 26° | 13° |
| 75 ms | 18° | -1° (unstable) |

---

# Part 2 – How Much of the Delay Margin Does the Sample Time Use?

## Summary
This second part runs the same two controllers at a fixed sample time. It checks a simple rule: a digital controller adds a delay of up to 1.5 times its sample time. The rule is compared with the exact stability limit of the sampled loop, with Simulink simulations, and with 300 random loops.

## Project Overview
A controller that runs at a fixed sample time $T_s$ adds delay in two ways:

- **Hold**: the output is held for a full sample. On average, it is half a sample old.
- **Compute**: if the code writes the output at the next tick, the output is one more sample late.

In the worst case, the total is $1.5~T_s$. It adds to the other delays, so the loop is stable while:

$$
1.5~T_s + D_{other} < D_m
$$

Where:
- $T_s$ is the sample time.
- $D_{other}$ is the sum of the sensor, network, and actuator delays.
- $D_m$ is the delay margin of the continuous loop.

This is the limit of stability, not a target. At the limit there is no phase margin left.

## Simulink Implementation

`Delay_Margin_Sampled.slx` contains the discrete controller (Tustin), a one-sample compute delay that can be switched off, the output hold, a transport delay for the other delays, and the continuous plant.

The maximum step size of the model is 1 ms. The Transport Delay block interpolates between solver steps, so larger steps turn the held output into a ramp and the delay of the hold is lost.

## Results and Performance

The sampled loop at 50 ms, compared with the continuous loop with 75 ms of delay:

![Step responses of the sampled loop at 50 ms and of the continuous loop with 75 ms of delay, for both controllers](./images/sample_time_check.png)

Largest stable sample time, with the output written at the next tick:

| Other delays | Controller 1: rule | Controller 1: exact | Controller 2: rule | Controller 2: exact |
|---|---|---|---|---|
| 0 ms | 88.7 ms | 87.9 ms | 48.9 ms | 48.4 ms |
| 20 ms | 75.4 ms | 74.7 ms | 35.6 ms | 35.3 ms |
| 40 ms | 62.1 ms | 61.7 ms | 22.2 ms | 22.1 ms |

### Key Observations
- **Exact limit**: the rule is within about 1% for both controllers, always slightly optimistic.
- **Simulink**: the oscillation shrinks 2% below the exact limit and grows 2% above it, in all 12 cases tested.
- **300 random loops (PID with filtered derivative)**: with a total delay of up to 90% of the delay margin, none is unstable. At 110%, 294 are.

### Limits
- **Output written as soon as it is computed**: the delay becomes $0.5 T_s$ plus the compute time. This version can call an unstable loop stable when the sampling is slow. In the random loops, it held in every case with $T_s \omega_p \leq 0.5$, which is about 12 samples per cycle at $\omega_p$.
- **Discretization method**: the results are for Tustin. With a zero-order hold conversion of the controller, the limit for controller 1 drops from 87.9 ms to 75.3 ms.
- **Linear loops only**: actuator saturation and integrator windup are not included.

## Key Takeaways
- The same phase margin does not mean the same robustness to delay.
- The sample time is one more delay in the loop: count $1.5~T_s$ in the worst case.
- If $T_s$ is below 1/15 of the delay margin, it costs less than 10% of the phase margin.

## Files
- **`Run.m`**: Bode diagrams of the two loops and simulations with three delays.
- **`Delay_Margin.slx`**: continuous loop with a transport delay, used by both scripts.
- **`Sample_Time_Check.m`**: all the checks of Part 2. It takes about 2 minutes.
- **`Delay_Margin_Sampled.slx`**: sampled loop, used by `Sample_Time_Check.m`.

Both scripts need MATLAB, Simulink, and Control System Toolbox.

---

## Author
This project is developed by Simone Bertoni. Learn more about my work on my personal website - [Simone Bertoni - Control Lab](https://simonebertonilab.com/).

## Contact
For further communication, connect with me on [LinkedIn](https://www.linkedin.com/in/simone-bertoni-control-eng/).
