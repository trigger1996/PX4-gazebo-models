# PX4 x500 Variable Arm Length

Start the PX4 SITL model:

```sh
make px4_sitl gz_x500_variable
```

While the model is flying, set the radial extension relative to the default
geometry. The supported range is `0.0` to `0.20` meters:

```sh
python3 Tools/simulation/gz/scripts/set_x500_variable_arm_length.py 0.10
python3 Tools/simulation/gz/scripts/set_x500_variable_arm_length.py 0
```

For the automatic demo, start this helper in a second terminal before or after
takeoff. It waits until the vehicle is airborne, then cycles the arm extension:

```sh
python3 Tools/simulation/gz/scripts/demo_x500_variable_arm_length.py
```

To repeat the sequence continuously for a longer demo:

```sh
python3 Tools/simulation/gz/scripts/demo_x500_variable_arm_length.py --repeat 10
```

The command updates the Gazebo prismatic joints and the PX4 control allocation
rotor positions together. The PX4 `CA_ROTOR*_PY` values use PX4's lateral-axis
sign convention, which is opposite to the Gazebo model-frame `y` sign for this
airframe. Each sliding arm carries the motor stator mass and the rotor link, so
the Gazebo vehicle inertia and motor-model thrust application points change with
the arm extension.

## Ring rotor geometry

The ring-rotor body is built from four fixed `ring_rotor_body_part.STL` visuals
and matching STL mesh collisions on `base_link`. These body-part poses are
precomputed from the CAD origin offsets and should not be changed when tuning
the motor wheelbase:

```xml
<pose> 0.234995655 -0.052408235 -0.020 1.57079632679 0  3.14159265359</pose>
<pose> 0.052408235  0.234995655 -0.020 1.57079632679 0 -1.57079632679</pose>
<pose>-0.234995655  0.052408235 -0.020 1.57079632679 0  0</pose>
<pose>-0.052408235 -0.234995655 -0.020 1.57079632679 0  1.57079632679</pose>
```

The body-part ordering is:

```text
ring_rotor_body_part_0: front-right side, yaw pi
ring_rotor_body_part_1: rear-right side, yaw -pi/2
ring_rotor_body_part_2: rear-left side, yaw 0
ring_rotor_body_part_3: front-left side, yaw pi/2
```

The initial and minimum motor-to-motor diagonal wheelbase is `610.5 mm`. This is
set by the arm/motor coordinates, not by moving the body-part STL poses. The
corresponding default motor coordinate magnitude is:

```text
610.5 mm / (2 * sqrt(2)) = 215.844 mm
```

The prismatic arm extension lower limit is `0.0 m`, so the minimum and initial
wheelbase are the same. Positive extension moves the motors and propellers
outward while PX4 `CA_ROTOR*_PX/PY` is updated by
`set_x500_variable_arm_length.py`.
