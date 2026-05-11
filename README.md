# Controls_IS
Our code for a Control Theory IS in the Spring of 2026

## VESC steering + velocity harness

This repository includes a small Python harness for sending a steering servo
position and drive velocity to a VESC over its serial protocol.

Install dependencies:

```bash
python -m pip install -r requirements.txt
```

On the Raspberry Pi, start the `pigpio` daemon before running the receiver
pipeline:

```bash
sudo pigpiod
```

Edit hardware and calibration constants in `src/globals.py`. The full pipeline
defaults to `DRY_RUN_VESC = True`, so it prints packets instead of opening the
serial port until you flip that flag.

Run the full piped process harness:

```bash
python -m src.pipeline_harness
```

The main harness reads a Traxxas receiver connected to Raspberry Pi GPIO. Configure
the BCM GPIO pins in `src/globals.py`:

```python
RECEIVER_STEERING_PIN = 17
RECEIVER_THROTTLE_PIN = 27
```

The receiver node expects standard RC PWM pulses, usually around `1000 us` to
`2000 us` with center near `1500 us`. It publishes Python dictionaries into the
pipe with `steering_angle_deg`, `velocity_mps`, raw pulse widths, and timestamp.

Important Pi wiring note: Raspberry Pi GPIO is not 5 V tolerant. If the receiver
signal is 5 V, level-shift it before connecting to the Pi. Receiver ground and Pi
ground must be common. BCM 17 and BCM 27 are ordinary GPIO choices; SPI/I2C pins
are not needed for standard RC PWM capture.

The current process layout is:

```text
traxxas_input_node.py -> control_node.py -> vesc_node.py
```

`pipeline_harness.py` spawns one multiprocessing runner per node and connects
them with one-way `multiprocessing.Pipe` objects. Messages are plain Python
objects, currently dictionaries with steering angle, velocity, timestamp, and a
quit flag.

The harness maps steering angle to `pyvesc.SetServoPosition`, whose value is in
the VESC servo range `[0.0, 1.0]`. The default steering calibration maps
`-30 deg -> 0.15`, `0 deg -> 0.50`, and `30 deg -> 0.85`; tune these for your
servo linkage before driving at speed.

Velocity is converted to VESC RPM/eRPM using:

```text
erpm = velocity_mps / (pi * wheel_diameter_m) * 60 * gear_ratio * motor_pole_pairs
```

Tune `WHEEL_DIAMETER_M`, `GEAR_RATIO`, `MOTOR_POLE_PAIRS`, and `MAX_ERPM` for
the vehicle.

### Wiring/configuration check

`pyvesc` sends packets over UART/USB serial. It does not itself generate a PPM
waveform. The expected setup is:

- Host computer USB serial or USB-to-UART connected to the VESC serial interface.
- Servo plugged into the VESC servo/PPM 3-pin header, with signal on the servo
  signal pin and a shared ground.
- VESC Tool configured to enable servo output. On typical VESC firmware this is
  under app/general settings.
- Servo power budget checked. Do not assume the VESC 5 V rail can safely power a
  high-current steering servo under load.

If your servo signal is wired directly to a computer or microcontroller PPM pin,
this harness is the wrong transport; use a PWM/PPM generator library on that
device instead, or move the servo to the VESC servo output and control it with
`SetServoPosition`.
