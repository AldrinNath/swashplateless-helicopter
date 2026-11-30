# Swashplateless Helicopter

A single-rotor helicopter that flies **without a swashplate**: roll and pitch come from the main motor alone.

<p align="center">
  <img src="images/heli_side.webp" alt="Swashplateless helicopter, side view" width="85%">
</p>

<p align="center">
  <img src="images/heli_front.webp" alt="Front three-quarter view" width="45%">
  <img src="images/heli_rear.webp" alt="Rear three-quarter view" width="45%">
</p>

## 🎥 Hover flight

<p align="center">
  <a href="images/hover_flight.mp4">
    <img src="images/hover_flight.gif" alt="Swashplateless helicopter hovering indoors" width="70%">
  </a>
  <br>
  <em>Indoor hover with only two actuators (preview at 2× speed). <a href="images/hover_flight.mp4">Watch the full 1-minute flight ▶</a></em>
</p>

Conventional helicopters get cyclic blade pitch from a swashplate driven by three or more servos. That makes the rotor head complex, fragile and hard to build at small scale. Here, the main motor's torque is **modulated once per revolution**, synchronised to the rotor angle read by a magnetic encoder. Two **passive hinges skewed at 45°** turn the resulting blade lead-lag motion into cyclic pitch. The whole vehicle hovers stably with just **two actuators**: the main motor and the tail motor.

## How it works

| Axis | Method |
| --- | --- |
| Roll / pitch | 1/rev torque modulation of the main motor, phase-locked to the AS5047P encoder angle, with angle and rate loops |
| Collective (thrust) | Rotor speed, set by a feed-forward + PI RPM governor |
| Yaw | Tail rotor, heading-hold cascade with rotor-speed feed-forward |
| Altitude | Optical flow + time-of-flight sensors, EKF state estimate, altitude hold |

**Flight controller:** Teensy 4.1
- **4 kHz motor interrupt:** reads the encoder and generates the modulated DShot300 commands
- **1 kHz control loop:** attitude (MPU6050, Mahony filter), yaw and governor
- FlySky FS-iA10B receiver (PPM), SD-card CSV logging, RGB LED + buzzer status, power-on self-test
- Safety: arming interlocks, RC-loss failsafe (level and spool down), GUI heartbeat, IMU-loss and overspeed cut-off

## Test rigs

Every control loop was tuned on a test stand before free flight.

| Rotor test stand | Full-vehicle roll rig |
| --- | --- |
| ![Rotor on a single-axis test stand](images/rotor_test_stand.jpg) | ![Helicopter on a roll gimbal rig](images/heli_gimbal_rig.jpg) |
| Main rotor alone on a pivoting arm: the encoder, DShot modulation, phase sweeps and the first closed-loop roll tests were done here. | The complete helicopter mounted on a free-rolling axle, used to tune attitude control safely before flying. |

## Repository layout

| Folder / file | What's in it |
| --- | --- |
| [`heli_bringup/`](heli_bringup) | Main flight firmware (Arduino / Teensy 4.1) |
| [`heli_gui/`](heli_gui) | Python ground-station GUI: live telemetry, tuning, parameters, SD logs, models |
| [`matlab/`](matlab) | System identification and flight-log analysis (cyclic, yaw, hover RPM, thrust) |
| [`report/`](report) | Project report (LaTeX) and the hover-efficiency study |
| [`images/`](images) | Photos of the helicopter and test rigs |
| `as5047p_spi_test/`, `dshot_*_test/` | Bring-up tests for the encoder and the DShot ESC output |
| `roll_phase_sweep/`, `modulation_response_test/` | Finding the modulation phase, rotor dead zone and usable amplitude |
| `roll_closed_loop/`, `sine_follow_plot/` | First closed-loop roll tests on the test stand |
| `rotor_gui.py`, `step_identify.py`, `rotor_sysid_design.m` | Test-stand GUI and step-response system identification |

## Running the GUI

```bash
pip install numpy matplotlib pyserial
python heli_gui/run_gui.py
```

Open `heli_bringup/heli_bringup.ino` in the Arduino IDE with Teensyduino to build the firmware. Type `help` in the serial monitor for the command list.

> ⚠️ This drives real spinning rotors. Remove the blades for bench testing and keep clear when armed.

## Credits

Built by **Aldrin Nath** and **Nandan K**, guided by **Prof. L. Umanand**, Department of Electronic Systems Engineering, Indian Institute of Science (IISc), Bangalore. November 2026.
