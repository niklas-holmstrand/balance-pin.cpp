Project to play with hw/mech/sw, especially control technology.


Hw is initially powerful stepper motor (NEMA 17 1.2 A) driving a wagon (some 3D printing) along a linear guide. At the wagon a pole (free spinning) is attached with a rotary encoder (AS5048a) to read angle of that pole. All controlled by a Teensy4.0 board.

A lot of interesting physics, LQR, PID issues. Ultimate goal is to make it balance the pin and compensate for disturbances e.g. a light push.
