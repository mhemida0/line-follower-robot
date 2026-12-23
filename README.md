# Autonomous PID Line Follower Robot

An autonomous differential-drive **line-following robot** built with an Arduino microcontroller, IR reflectance sensors, L298N dual H-bridge motor driver, and closed-loop **PID control** for smooth, high-speed path tracking.

---

## Robot Prototype

![Line Follower Robot](images/line_follower.jpg)

---

## Key Features
- **Closed-Loop PID Steering:** Weighted multi-sensor error estimation with tunable `Kp`, `Ki`, and `Kd` gains for smooth cornering and minimal oscillation.
- **Differential PWM Motor Control:** Independent left/right motor speed modulation via L298N H-bridge.
- **Line-Loss Recovery:** Remembers the last known error sign to steer smoothly back onto sharp bends.

---

## Hardware Components
- Arduino Uno Microcontroller
- 5-Channel IR Reflectance Sensor Array (`A0–A4`)
- L298N Dual H-Bridge Motor Driver (`D5–D10`)
- 2x Geared DC Motors + Caster Wheel + Acrylic Chassis
- Li-ion Battery Pack

---

## Author
**Mohamed Ahmed Hemida** — Mechatronics Engineering  
- GitHub: [@mhemida0](https://github.com/mhemida0)  
- LinkedIn: [linkedin.com/in/mhemida0](https://www.linkedin.com/in/mhemida0/)  
- Email: `m.hemida.eng@gmail.com`
