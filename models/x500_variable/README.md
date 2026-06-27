# PX4 x500 Variable Arm Length

Start the PX4 SITL model:

```sh
make px4_sitl gz_x500_variable
```

While the model is flying, set the radial extension relative to the default
geometry. The supported range is `-0.08` to `0.12` meters:

```sh
python3 Tools/simulation/gz/scripts/set_x500_variable_arm_length.py -0.05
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
