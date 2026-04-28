# Controller Design for a DC servo motor
We consider a system with a fixed start time (t0) and a fixed end time (T). 
Our aim is to choose the Voltage (Va) over the time interval [0,T] to accomplish:
1. Use minimum energy as possible over the duration.
2. End up close to the target angular position at time T.

The cost (objective) function to be minimized:

$$J = \int_{0}^{T} V_a^2(t)\ dt + 3(\theta_L(T) - \theta_L^*)^2$$

The cost makes this trade off because more aggressive voltage gets closer to the target but costs more energy
