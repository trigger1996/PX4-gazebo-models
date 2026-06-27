# PX4 x500 Variable Arm Length

Start the PX4 SITL model:

```sh
make px4_sitl gz_x500_variable
```

While the model is flying, set the radial extension relative to the default
geometry. The supported range is `0.0` to `0.15` meters:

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
airframe. Each sliding arm carries the motor stator mass, rotor link, propeller,
so the motor and propeller thrust points expand with the arm extension. The
ring-rotor body parts are separate prismatic links driven by the same extension
command, so the visible ring frame expands outward with the motors.

## Ring rotor geometry

`base_link` is the virtual center of the airframe. The ring-rotor body is built
from four `ring_rotor_body_part.STL` links whose initial link poses are the CAD
alignment values below. These pose values are the body parameters for the demo;
the `z` value stays `0.020` and is not compensated when the parts move.

```xml
ring_rotor_body_part_0: <pose> 0.234995655 -0.052408235 0.020 1.57079632679 0  3.14159265359</pose>
ring_rotor_body_part_1: <pose> 0.052408235  0.234995655 0.020 1.57079632679 0 -1.57079632679</pose>
ring_rotor_body_part_2: <pose>-0.234995655  0.052408235 0.020 1.57079632679 0  0</pose>
ring_rotor_body_part_3: <pose>-0.052408235 -0.234995655 0.020 1.57079632679 0  1.57079632679</pose>
```

The body part links use zero local visual/collision poses; the initial geometry
is held by each link pose above. Their prismatic joints move only in the model
`xy` plane:

```text
ring_rotor_body_part_0: same expansion axis as arm_0, yaw pi
ring_rotor_body_part_1: same expansion axis as arm_2, yaw -pi/2
ring_rotor_body_part_2: same expansion axis as arm_1, yaw 0
ring_rotor_body_part_3: same expansion axis as arm_3, yaw pi/2
```

The initial and minimum motor-to-motor diagonal wheelbase is `610.5 mm`. This is
set by the arm/motor coordinates, not by moving the body-part STL poses. The
corresponding default motor coordinate magnitude is:

```text
610.5 mm / (2 * sqrt(2)) = 215.844 mm
```

The prismatic arm extension lower limit is `0.0 m`, so the minimum and initial
wheelbase are the same. Positive extension up to `0.15 m` moves the motors,
propellers, and matching ring body parts outward while PX4 `CA_ROTOR*_PX/PY` is
updated by `set_x500_variable_arm_length.py`.
