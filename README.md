# wolf_estimation

ROS 2 ament package for the estimation libraries used by the WoLF controller.
The supported workspace targets ROS 2 Jazzy. Estimation is separated from ROS
transport: the controller owns measured inputs and publishes its telemetry.

| Library | Supported API and responsibility |
| --- | --- |
| `kf_estimation` | `KalmanFilterEstimatorInterface`, state/input structures and the Kalman filter |
| `kf_estimation_rbdl` | `KalmanFilterEstimatorRbdl`, kinematics from the same RBDL model used by the controller |
| `qp_estimation` | `QPEstimatorInterface`, contact-based base height and velocity estimates |

The following source-build commands are for maintainers inside a prepared
builder/development container:

```bash
colcon build --packages-up-to wolf_estimation
source install/setup.bash
```

Estimator reset initializes quaternions to identity before accepting measured
samples. The core owns its RBDL estimator and passes joint, IMU and contact data
to it directly. The RBDL estimator selects the three inputs for each of the
four legs using the SRDF leg groups and RBDL generalized-coordinate indices.
The controller's full model retains the measured arm state for whole-body
dynamics. The controller does not need the planner's Pinocchio dependency
closure to build or run.

## Integration and limits

The controller constructs `KalmanFilterEstimatorRbdl` directly and owns the
state-estimation interface for measured joint, IMU, contact and external
odometry data. The planner uses its own Pinocchio dynamics model. Estimation
libraries do not own an independent ROS transport or localization node.

Use the [WoLF Docker setup](https://github.com/graiola/wolf-setup) for the
coordinated installed packages. The [controller lifecycle reference](https://github.com/graiola/wolf_controller/blob/master/docs/runtime_lifecycle.md)
describes the model-backed tests and input validity checks. The estimation build
alone does not establish physical-state accuracy or walking stability.
