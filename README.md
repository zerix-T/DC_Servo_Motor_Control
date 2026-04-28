# Controller Design for a DC servo motor
We consider a system with a fixed start time (t0) and a fixed end time (T). 
Our aim is to choose the Voltage (Va) over the time interval [0,T] to accomplish:
1. Use minimum energy as possible over the duration.
2. End up close to the target angular position at time T.

The cost (objective) function to be minimized:

$$J = \int_{0}^{T} V_a^2(t)\ dt + 3(\theta_L(T) - \theta_L^*)^2$$

The cost makes this trade off because more aggressive voltage gets closer to the target but costs more energy
- The integral term
$\[
\int_0^T V_a^2 \ dt
\]$
is the running cost. It accumulates the square of the voltage at every instant. Squaring ensures that both positive and negative voltages are penalised equally, and large voltages are penalised more heavily than small ones. Minimising this term means using gentle, smooth voltage inputs.

- The terminal cost
$\[
3(\theta_L(T) \- \theta_L^\*)^2
\]$
is evaluated only at the final time T. It penalises the square of the position error at the end of the manoeuvre. The factor '3' controls how tightly we demand the final position to match $\theta^*$. A larger coefficient forces the controller to prioritise landing accurately, even at the cost of more energy.

- There is no term penalising states during the motion, the controller does not care how large the current or speed become during the journey, only how much voltage energy was used and where it ends up.
