# Vehicle Info Util

## Purpose

This package is to get vehicle info parameters.

### Description

In [here](https://autowarefoundation.github.io/autoware-documentation/main/design/autoware-architecture-v1/interfaces/components/vehicle-dimensions/), you can check the vehicle dimensions with more detail.
The current format supports only the Ackermann model. This file defines the model assumed in autoware path planning, control, etc. and does not represent the exact physical model. If a model other than the Ackermann model is used, it is assumed that a vehicle interface will be designed to change the control output for the model.

### Versioning Policy

We have implemented a versioning system for the `vehicle_info.param.yaml` file to ensure clarity and consistency in file format across different versions of Autoware and its external applications. Please see [discussion](https://github.com/orgs/autowarefoundation/discussions/4050) for the details.

#### How to Operate

- The current file format is set as an unversioned base version (`version:` field is commented out).
- For the next update involving changes (such as additions, deletions, or modifications):
  - Uncomment and update the version line at the beginning of the file.
  - Initiate versioning by assigning a version number, starting from `0.1.0`. Follow the semantic versioning format (MAJOR.MINOR.PATCH).
  - Update this Readme.md too.
- For subsequent updates, continue incrementing the version number in accordance with the changes made.
  - Discuss how to increment version depending on the amount of changes made to the file.

```yaml
/**:
  ros__parameters:
    # version: 0.1.0 # Uncomment and update this line for future format changes.
    wheel_radius: 0.383
    ...
```

#### Why Versioning?

- Consistency Across Updates: Implementing version control will allow accurate tracking of changes over time and changes in vehicle information parameters.
- Clarity for External Applications: External applications that depend on `vehicle_info.param.yaml` need to reference the correct file version for optimal compatibility and functionality.
- Simplified Management for Customized Branches: Assigning versions directly to the `vehicle_info.param.yaml` file simplifies management compared to maintaining separate versions for multiple customized Autoware branches. This approach streamlines version tracking and reduces complexity.

### Scripts

#### Minimum turning radius

```sh
$ ros2 run autoware_vehicle_info_utils min_turning_radius_calculator.py
yaml path is /home/autoware/pilot-auto/install/autoware_vehicle_info_utils/share/autoware_vehicle_info_utils/config/vehicle_info.param.yaml
Minimum turning radius is 3.253042620027102 [m] for rear, 4.253220695862465 [m] for front.
```

You can designate yaml file with `-y` option as follows.

```sh
ros2 run autoware_vehicle_info_utils min_turning_radius_calculator.py -y <path-to-yaml>
```

## Vehicle kinematics

Include `autoware/vehicle_info_utils/vehicle_kinematics.hpp` and call `autoware::vehicle_kinematics::from_vehicle_info(info)` to copy the wheel base, maximum steering angle, tread, and overhangs into `AckermannParams`. Use these parameters with the conversions, prediction, and footprint functions in `autoware_vehicle_kinematics`. The adapter does not clamp or validate fields.

The three `VehicleInfo::calc*` curvature/steering methods delegate to that library. `calcCurvatureFromSteerAngle` additionally retains its existing error log and NaN result for wheel bases below `1e-6` meters.

## Vehicle model selection

Include `autoware/vehicle_info_utils/vehicle_model.hpp` and create a model once during node
initialization:

```cpp
auto model = autoware::vehicle_kinematics::create_vehicle_model(node);
const auto steering = model->steer_angle_from_curvature(0.1);
const auto polygons = model->footprints(autoware::vehicle_kinematics::State{});
```

`create_vehicle_model(info)` always creates the built-in `AckermannModel` from `VehicleInfo`.
The node template accepts either a ROS node or a compatible node wrapper. It reads vehicle information through `VehicleInfoUtils` and declares the string
parameter `vehicle_model_plugin` with default `""` if it is not already declared. Empty selects
Ackermann; a nonempty value is a pluginlib lookup name. Selection happens at creation time.
Loading failures and null model results throw an exception containing that lookup name.

To supply a model, derive from `autoware::vehicle_info_utils::VehicleModelPlugin` and implement
`create(const VehicleInfo &, const VehicleModelParameterReader &)`, returning a
`std::shared_ptr<const VehicleModel>`. The reader provides `get_double`, `get_int`, `get_bool`,
`get_string`, and `get_double_array` callbacks. Each callback reads a parameter by name,
declaring it without a default if necessary, and throws when it is unset or has the wrong type.
For example, `parameters.get_double("model.wheel_base")` reads a model-specific wheel base.
Export the class with `PLUGINLIB_EXPORT_CLASS` using that base class, describe it in a plugin XML
file, and register the XML in CMake with
`pluginlib_export_plugin_description_file(autoware_vehicle_info_utils plugins.xml)`.
Set `vehicle_model_plugin` to the XML class name. The factory retains the model, plugin instance,
and loader together so the library remains loaded until the last returned model owner releases it.
The reader callbacks refer to the original node. Read model parameters during `create` and store
the resulting values; do not invoke callbacks after the node has been destroyed.

## Assumptions / Known limits

TBD.
