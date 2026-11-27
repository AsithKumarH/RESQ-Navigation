# Project report summary

Summary of *Firefighter Indoor Navigation and Rescue Assistance System*, Engineering Clinics project report, VIT-AP University, October 2026. The full report is in [Project_Report.pdf](Project_Report.pdf).

## Problem

Firefighters inside burning buildings work in near-zero visibility, without GPS, and with little knowledge of how the fire is spreading. Disorientation and delayed rescue of a downed firefighter are among the most serious risks. The goal is a small wearable node plus a monitoring station that can:

- estimate indoor position without GPS
- sense movement and temperature
- transmit the data wirelessly
- raise timely alerts
- recommend the safest exit route

## Two parts of the work

| | **Built prototype** (this repo's firmware) | **Simulated design** (report sections 5.3 to 6) |
|---|---|---|
| Positioning | IMU dead reckoning with grid-locked heading and step counting | UWB two-way ranging to four fixed anchors, trilateration by least squares |
| Sensing | MPU6050, 3x HC-SR04 sonar | UWB tag, IMU, thermal sensor |
| Output | Bluetooth serial text on a phone | Live dashboard map |
| Routing | Dijkstra over the walked route graph | Dijkstra with temperature-weighted edge costs |
| Alerts | Obstacle and side-wall buzzer | High temperature, no motion, danger zone |
| Status | Implemented, bench/model tested | **Software simulation only**, to be confirmed on hardware |

## Simulated results (UWB design)

Positioning was simulated on the four-anchor layout of the building model (about 4 m by 3 m, one anchor at each corner), with Gaussian noise added to the ranges and 2,000 random positions per case.

| Ranging noise (std. dev.) | Mean error | 95th percentile error |
|---|---|---|
| 5 cm | 5.3 cm | 10.9 cm |
| 10 cm | 10.6 cm | 21.9 cm |
| 20 cm | 21.5 cm | 42.7 cm |

The error is roughly equal to the ranging noise, so four corner anchors do not amplify the noise much inside the model.

![Simulated positioning error](images/fig3_positioning_error.png)

### Alert rules (simulated)

| Alert | Condition | Default threshold |
|---|---|---|
| High temperature | Measured temperature at or above limit | 60 °C (model) |
| No motion | Accelerometer activity below limit for set time | 30 s |
| Danger zone | Estimated position inside a zone marked dangerous | Zone list set by operator |

A test input of 66 °C, 35 s without motion and a position in a marked zone produced all three alerts, and each rule also fired on its own.

### Temperature-aware routing (simulated)

The building is a graph of rooms, corridor and exit. The cost of entering zone *j* is `cost(i → j) = d_ij × f(T_j)`, where the heat factor *f* is 1 at or below 40 °C, rises linearly to 5 at 60 °C, and is a very large penalty at or above 60 °C. Dijkstra's algorithm finds the cheapest path.

| Corridor temperature | Route chosen from Room C | Route cost |
|---|---|---|
| 30 °C (normal) | Room C → Corridor → Exit | 4.5 |
| 50 °C (hot) | Room C → Room D → Exit | 5.0 |
| 65 °C (danger) | Room C → Room D → Exit | 5.0 |

![Building model](images/fig2_building_model.png)

## Limitations stated in the report

- Real UWB includes non-line-of-sight bias and outliers that Gaussian noise does not capture, so hardware error is expected to be larger.
- Temperature thresholds are scaled for a laboratory model, and the room graph is hand-defined.
- Temperature is measured only where the firefighter stands.
- Not tested in real smoke or heat; the node is not rated for firefighting conditions.

## Future scope (from the report)

Validate on the physical model with measured numbers; fixed temperature sensors in each room; Kalman-filter fusion of IMU and UWB; 3D positioning for multiple floors; multi-firefighter tracking with a team display; a mesh radio link; and a heat- and water-tolerant enclosure.

## References

1. F. Zafari, A. Gkelias and K. K. Leung, "A survey of indoor localization systems and technologies," *IEEE Communications Surveys & Tutorials*, vol. 21, no. 3, pp. 2568–2599, 2019.
2. P. Bahl and V. N. Padmanabhan, "RADAR: An in-building RF-based user location and tracking system," in *Proc. IEEE INFOCOM*, 2000, pp. 775–784.
3. A. Alarifi et al., "Ultra wideband indoor positioning technologies: Analysis and recent advances," *Sensors*, vol. 16, no. 5, art. 707, 2016.
4. *IEEE Standard for Low-Rate Wireless Networks*, IEEE Std 802.15.4-2020, 2020.
5. Qorvo, "DW3000 family user manual," manufacturer documentation.
6. Melexis, "MLX90614 family infrared thermometer datasheet," manufacturer documentation.
7. NFPA 1982, *Standard on Personal Alert Safety Systems (PASS)*, National Fire Protection Association.
8. E. W. Dijkstra, "A note on two problems in connexion with graphs," *Numerische Mathematik*, vol. 1, pp. 269–271, 1959.
