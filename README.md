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
to it directly. The controller does not need the planner's Pinocchio dependency
closure to build or run.

## Retired unused interfaces

The ROS 2 modernization removes the ROS 1 lidar/visual adapters, PCL dependency,
standalone visual-odometry adapter/node, standalone Kalman ROS wrapper, and
optional Pinocchio Kalman backend. There is no backend-selection CMake option.
The planner continues to own its separate Pinocchio model.

Before removal, a consumer search across the coordinated WoLF repositories and
Tactix C2 found the standalone adapters referenced only within this package.
`wolf_controller::StateEstimator` constructs `KalmanFilterEstimatorRbdl`
directly. The unused visual node never initialized its transport, its adapter
contained unbounded TF waits, and the standalone Kalman wrapper had no input or
initialization forwarding. Retiring these paths removes nonfunctional APIs and
their dependency surface without replacing the active controller estimator.

See [wolf-setup](https://github.com/graiola/wolf-setup) for the compiled Docker
image containing the coordinated controller, planner and descriptions. Its
entrypoint loads installed packages without a host WoLF installation or runtime
workspace build. See `wolf_controller`'s native lifecycle and model-backed tests
for the coordinated controller path. External odometry is consumed by that controller's
existing state-estimation interface; no removed adapter is required.
