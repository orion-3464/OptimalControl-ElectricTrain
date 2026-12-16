# Optimal control of an electric train

**Nikolaos Kordas · NTUA · Advanced Control Systems**

I studied how an electric train could travel 10 m in 10 s and come to rest, with motor current limited to ±2 A in the trajectory optimization. The question that interested me was what would happen if the train started one metre behind its planned position.

[MATLAB implementation](coursework/train/train.m) · [Simulink model](coursework/train/lqr.slx)

![Block diagram embedded in the original train model](assets/original-model.png)

## What the starting error showed

The assignment specified the motor model, drag terms and cost. I derived the state and costate equations using Pontryagin’s minimum principle and solved the boundary-value problem with MATLAB’s `bvp4c`.

When I replayed the same current from a different starting position, the train kept the one-metre offset. The acceleration depends on speed and current, so changing position alone leaves the speed history unchanged. I then linearized the dynamics along the nominal trajectory, integrated the Riccati equation backwards and used the time-varying gains in Simulink.

![Open-loop offset](assets/report/t002.png)

[All original report figures](FIGURES.md)

## Inspect the original work

Start MATLAB in [coursework/train](coursework/train/) with a fresh workspace. The script clears variables and closes figures. Run the entire script before opening the model so that the gain tables and nominal inputs are available.

```matlab
train
open_system('lqr.slx')
```

The [preliminary exercises](coursework/) cover [minimum-time switching](coursework/problem1/), [a boundary-value problem](coursework/problem2/) and [time-varying optimal control](coursework/problem3/). Open each from its own directory. Two models share the name `simulation.slx`, so close one before opening the other. The preliminary LQR example requires Control System Toolbox.

## What I would revisit

The submitted script reuses `R` for electrical resistance (0.3) and feedback weight (2). The final calculation of `u_nom` therefore uses the feedback weight. The diagram also lacks a final limit on combined current. These files preserve the submission unchanged. The saved model alone does not reproduce every initial condition studied in the report.

[Later numerical replay with Codex assistance](REPLAY.md) documents a separate implementation and its results. Those plots were generated in Python.
