# Results: rotorpy vs Isaac Sim (quadrotor), and the fixed-wing variant

Seed 0, Crazyflie quadrotors; fixed-wing = Aerosonde UAV. **In every pair, gamma and gamma_dot are identical in rotorpy and Isaac** (max difference 0); positions agree within 2-3 cm. Details, all numbers and the 16-run March batch: [PORTING.md](../PORTING.md).

The animations are previews (click for the full MP4): top view of the vehicles on their paths (dashed) and gamma with a time cursor, 2x real time. Fixed-wing positions are shown in mission units (the aircraft fly a copy scaled up in size and time, see PORTING.md). Download the folder and open `index.html` for the full-size page with playable videos.

## Isaac Sim viewport recordings (quadrotors)

Rendered by Isaac Sim (RTX) from the GUI viewport, real time (20 fps = one frame per MPC tick), seed 0. The camera follows the drones; the dots are each drone's last 15 s. Recording is visual only: the recorded runs are bit-identical to the unrecorded ones (gamma and positions, difference 0). Click a preview for the full MP4. Made with `tools/record_isaac_video.sh <scenario>`.

| Circles | Tunnel, sequential cost | Tunnel, competing cost |
|---|---|---|
| [![circles](isaac_gui/isaac_circles.gif)](isaac_gui/isaac_circles.mp4) | [![tunnel_sequential](isaac_gui/isaac_tunnel_sequential.gif)](isaac_gui/isaac_tunnel_sequential.mp4) | [![tunnel_competing](isaac_gui/isaac_tunnel_competing.gif)](isaac_gui/isaac_tunnel_competing.mp4) |

<sub>Previews play at 4x speed.</sub>

## Circles (3 drones)

| | rotorpy<br><sub>2026-12-04_15-01-25</sub> | Isaac Sim, quadrotor<br><sub>2026-12-04_15-01-53</sub> | Isaac Sim, fixed-wing<br><sub>2026-12-04_13-07-00</sub> |
|---|---|---|---|
| animation | [![animation](2026-12-04_15-01-25/preview.gif)](2026-12-04_15-01-25/animation.mp4) | [![animation](2026-12-04_15-01-53/preview.gif)](2026-12-04_15-01-53/animation.mp4) | [![animation](2026-12-04_13-07-00/preview.gif)](2026-12-04_13-07-00/animation.mp4) |
| Gammas | [![Gammas.png](2026-12-04_15-01-25/Gammas.png)](2026-12-04_15-01-25/Gammas.png) | [![Gammas.png](2026-12-04_15-01-53/Gammas.png)](2026-12-04_15-01-53/Gammas.png) | [![Gammas.png](2026-12-04_13-07-00/Gammas.png)](2026-12-04_13-07-00/Gammas.png) |
| Gamma_Dots | [![Gamma_Dots.png](2026-12-04_15-01-25/Gamma_Dots.png)](2026-12-04_15-01-25/Gamma_Dots.png) | [![Gamma_Dots.png](2026-12-04_15-01-53/Gamma_Dots.png)](2026-12-04_15-01-53/Gamma_Dots.png) | [![Gamma_Dots.png](2026-12-04_13-07-00/Gamma_Dots.png)](2026-12-04_13-07-00/Gamma_Dots.png) |
| trajectories_2d_with_desired | [![trajectories_2d_with_desired.jpg](2026-12-04_15-01-25/trajectories_2d_with_desired.jpg)](2026-12-04_15-01-25/trajectories_2d_with_desired.jpg) | [![trajectories_2d_with_desired.jpg](2026-12-04_15-01-53/trajectories_2d_with_desired.jpg)](2026-12-04_15-01-53/trajectories_2d_with_desired.jpg) | [![trajectories_2d_with_desired.jpg](2026-12-04_13-07-00/trajectories_2d_with_desired.jpg)](2026-12-04_13-07-00/trajectories_2d_with_desired.jpg) |
| fixedwing_tracks | - | - | [![fixedwing_tracks.png](2026-12-04_13-07-00/fixedwing_tracks.png)](2026-12-04_13-07-00/fixedwing_tracks.png) |
| fixedwing_errors | - | - | [![fixedwing_errors.png](2026-12-04_13-07-00/fixedwing_errors.png)](2026-12-04_13-07-00/fixedwing_errors.png) |

## Tunnel, sequential cost

| | rotorpy<br><sub>2026-12-04_01-27-42</sub> | Isaac Sim, quadrotor<br><sub>2026-12-04_01-30-27</sub> |
|---|---|---|
| animation | [![animation](2026-12-04_01-27-42/preview.gif)](2026-12-04_01-27-42/animation.mp4) | [![animation](2026-12-04_01-30-27/preview.gif)](2026-12-04_01-30-27/animation.mp4) |
| Gammas | [![Gammas.png](2026-12-04_01-27-42/Gammas.png)](2026-12-04_01-27-42/Gammas.png) | [![Gammas.png](2026-12-04_01-30-27/Gammas.png)](2026-12-04_01-30-27/Gammas.png) |
| Gamma_Dots | [![Gamma_Dots.png](2026-12-04_01-27-42/Gamma_Dots.png)](2026-12-04_01-27-42/Gamma_Dots.png) | [![Gamma_Dots.png](2026-12-04_01-30-27/Gamma_Dots.png)](2026-12-04_01-30-27/Gamma_Dots.png) |
| trajectories_2d_with_desired | [![trajectories_2d_with_desired.jpg](2026-12-04_01-27-42/trajectories_2d_with_desired.jpg)](2026-12-04_01-27-42/trajectories_2d_with_desired.jpg) | [![trajectories_2d_with_desired.jpg](2026-12-04_01-30-27/trajectories_2d_with_desired.jpg)](2026-12-04_01-30-27/trajectories_2d_with_desired.jpg) |

## Tunnel, competing cost

| | rotorpy<br><sub>2026-12-04_11-07-57</sub> | Isaac Sim, quadrotor<br><sub>2026-12-04_11-18-23</sub> |
|---|---|---|
| animation | [![animation](2026-12-04_11-07-57/preview.gif)](2026-12-04_11-07-57/animation.mp4) | [![animation](2026-12-04_11-18-23/preview.gif)](2026-12-04_11-18-23/animation.mp4) |
| Gammas | [![Gammas.png](2026-12-04_11-07-57/Gammas.png)](2026-12-04_11-07-57/Gammas.png) | [![Gammas.png](2026-12-04_11-18-23/Gammas.png)](2026-12-04_11-18-23/Gammas.png) |
| Gamma_Dots | [![Gamma_Dots.png](2026-12-04_11-07-57/Gamma_Dots.png)](2026-12-04_11-07-57/Gamma_Dots.png) | [![Gamma_Dots.png](2026-12-04_11-18-23/Gamma_Dots.png)](2026-12-04_11-18-23/Gamma_Dots.png) |
| trajectories_2d_with_desired | [![trajectories_2d_with_desired.jpg](2026-12-04_11-07-57/trajectories_2d_with_desired.jpg)](2026-12-04_11-07-57/trajectories_2d_with_desired.jpg) | [![trajectories_2d_with_desired.jpg](2026-12-04_11-18-23/trajectories_2d_with_desired.jpg)](2026-12-04_11-18-23/trajectories_2d_with_desired.jpg) |

## Mixed (the drones fall after ~33 s in both simulators, as in the original)

| | rotorpy<br><sub>2026-12-04_11-19-56</sub> | Isaac Sim, quadrotor<br><sub>2026-12-04_11-21-24</sub> |
|---|---|---|
| animation | [![animation](2026-12-04_11-19-56/preview.gif)](2026-12-04_11-19-56/animation.mp4) | [![animation](2026-12-04_11-21-24/preview.gif)](2026-12-04_11-21-24/animation.mp4) |
| Gammas | [![Gammas.png](2026-12-04_11-19-56/Gammas.png)](2026-12-04_11-19-56/Gammas.png) | [![Gammas.png](2026-12-04_11-21-24/Gammas.png)](2026-12-04_11-21-24/Gammas.png) |
| Gamma_Dots | [![Gamma_Dots.png](2026-12-04_11-19-56/Gamma_Dots.png)](2026-12-04_11-19-56/Gamma_Dots.png) | [![Gamma_Dots.png](2026-12-04_11-21-24/Gamma_Dots.png)](2026-12-04_11-21-24/Gamma_Dots.png) |
| trajectories_2d_with_desired | [![trajectories_2d_with_desired.jpg](2026-12-04_11-19-56/trajectories_2d_with_desired.jpg)](2026-12-04_11-19-56/trajectories_2d_with_desired.jpg) | [![trajectories_2d_with_desired.jpg](2026-12-04_11-21-24/trajectories_2d_with_desired.jpg)](2026-12-04_11-21-24/trajectories_2d_with_desired.jpg) |

## Lissajous

| | rotorpy<br><sub>2026-12-04_11-23-04</sub> | Isaac Sim, quadrotor<br><sub>2026-12-04_11-24-47</sub> | Isaac Sim, fixed-wing<br><sub>2026-12-04_14-35-32</sub> |
|---|---|---|---|
| animation | [![animation](2026-12-04_11-23-04/preview.gif)](2026-12-04_11-23-04/animation.mp4) | [![animation](2026-12-04_11-24-47/preview.gif)](2026-12-04_11-24-47/animation.mp4) | [![animation](2026-12-04_14-35-32/preview.gif)](2026-12-04_14-35-32/animation.mp4) |
| Gammas | [![Gammas.png](2026-12-04_11-23-04/Gammas.png)](2026-12-04_11-23-04/Gammas.png) | [![Gammas.png](2026-12-04_11-24-47/Gammas.png)](2026-12-04_11-24-47/Gammas.png) | [![Gammas.png](2026-12-04_14-35-32/Gammas.png)](2026-12-04_14-35-32/Gammas.png) |
| Gamma_Dots | [![Gamma_Dots.png](2026-12-04_11-23-04/Gamma_Dots.png)](2026-12-04_11-23-04/Gamma_Dots.png) | [![Gamma_Dots.png](2026-12-04_11-24-47/Gamma_Dots.png)](2026-12-04_11-24-47/Gamma_Dots.png) | [![Gamma_Dots.png](2026-12-04_14-35-32/Gamma_Dots.png)](2026-12-04_14-35-32/Gamma_Dots.png) |
| trajectories_2d_with_desired | [![trajectories_2d_with_desired.jpg](2026-12-04_11-23-04/trajectories_2d_with_desired.jpg)](2026-12-04_11-23-04/trajectories_2d_with_desired.jpg) | [![trajectories_2d_with_desired.jpg](2026-12-04_11-24-47/trajectories_2d_with_desired.jpg)](2026-12-04_11-24-47/trajectories_2d_with_desired.jpg) | [![trajectories_2d_with_desired.jpg](2026-12-04_14-35-32/trajectories_2d_with_desired.jpg)](2026-12-04_14-35-32/trajectories_2d_with_desired.jpg) |
| fixedwing_tracks | - | - | [![fixedwing_tracks.png](2026-12-04_14-35-32/fixedwing_tracks.png)](2026-12-04_14-35-32/fixedwing_tracks.png) |
| fixedwing_errors | - | - | [![fixedwing_errors.png](2026-12-04_14-35-32/fixedwing_errors.png)](2026-12-04_14-35-32/fixedwing_errors.png) |

