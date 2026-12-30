# gps-denied-uav-decision

Repository of an undergraduate project on decision making for multirotor UAVs in GNSS-denied environments. When the GNSS signal is lost during a mission, the vehicle either continues on LiDAR odometry or makes a controlled landing. The project studies this decision in simulation. The repository holds the code of the decision layer, the data collection and evaluation scripts, the trained model and the labels of the flights.

Software: ROS 2 Jazzy, Gazebo Harmonic, PX4 SITL, RTAB-Map.

## Decision layer

The layer has three parts. A bridge gives the LiDAR odometry to PX4 after the GNSS loss. A decision node chooses between continuing and landing, and an Edge AI model runs inside that node with ONNX Runtime. All real-time code is C++ (ROS 2, ament_cmake).

| Folder | Contents |
|---|---|
| `ros2/odometry_bridge` | Bridge from the RTAB-Map `icp_odometry` output to the PX4 external vision input (`/fmu/in/vehicle_visual_odometry`). It has a quality gate, a return check, a camera fallback and a camera-LiDAR cross-check (limit 1 m plus 2% of the GNSS-free path). It publishes the model inputs on `/model_input`. `px4_imu` gives the PX4 attitude to the odometry as an IMU |
| `ros2/decision_node` | State machine (NORMAL, GNSS_LOSS, UNCERTAIN, SAFE), landing site selection from a ground map, the Edge AI model (`edge_ai_model.hpp`, `model_input.hpp`) and unit tests. `tools/` has two programs: one compares the C++ inputs with Python, the other measures the model run time |
| `ros2/odometry_corruptor` | Test node that cuts the odometry and gives it back shifted, to test the bridge |
| `ros2/flight_command` | Node that sends PX4 a go-to-target command |
| `simulation/` | x500 models with LiDAR, optical flow and depth camera, the forest ground and the worlds. Long-route forest worlds are generated with `tools/strip_world.py` |
| `task3/gnss_health_monitor` | GNSS health monitor from an intermediate study on the MRS UAV System |
| `tools/measurement/` | Flight, data collection and evaluation scripts. Data flight `data_flight.sh`, comparison series `evaluation.sh`, dataset `dataset.py`, cross-validation `cross_validation.py`, ONNX export `onnx_export.py`, analysis `evaluation_analysis.sh` (Python and R) |
| `data_collection/` | Labels of the 218 data flights (`labels.jsonl`), the model inputs (`dataset/`), the trained model (`model_np/mlp.onnx`, threshold in `mlp_info.json`) and the cross-validation and test results |
| `evaluation/` | Comparison of three methods (conservative rule, wide-limit rule, Edge AI) on 30 scenarios: `results.csv`, `clmm.csv`, `analysis.json` |
| `*/logs/` | Label, world information, decision node and bridge logs of each flight. The PX4 flight logs (`.ulg`, 19 GB in total) and the ROS 2 recordings are left out because of their size |

The scripts assume this repository is at `~/GP/gps-denied-uav-decision` and the data and script folders are under `~/GP`. Another layout needs the paths changed. The scikit-learn version of the model (`mlp.pkl`) is not in the repository. The ONNX version that runs on the vehicle is.

Most flight logs keep the Turkish file names, keys and log lines they were recorded with. `tools/measurement/compat.py` maps them to the current names, so the analysis scripts read old and new logs alike. Run and world names (`v_tam_t111_k0.86_1`, `cam_ormani`, `seyrek_05`) are identifiers in the recorded data and keep their original form.

## Results

Data: 218 flights in generated strip forests (five tree densities, routes of 417-1102 m, GNSS cut at a random point of the route). The label comes from a forced-continue run of each scenario: "continue" if the vehicle landed within 3 m of the target without a crash, otherwise "land". Seeds 101-110 (198 flights, 50 continue) were used for training and model selection with leave-one-seed-out cross-validation. Seeds 111-112 (20 flights) were kept for a single final test.

The decision threshold was set with the Neyman-Pearson umbrella algorithm, so that the false continue rate exceeds 5% with a probability of at most 5%. In cross-validation the chosen model (MLP, 8 inputs) caught 25 of the 50 continue flights with 4 false continues out of 148. A rule on the remaining path alone caught 8 with 3 false continues. On the test seeds the MLP reached an AUC of 0.98, with 3 of 10 continue flights caught and no false continue.

Closed-loop comparison (30 scenarios on seeds 111-113, each flown with the three methods). Outcome levels: 4 arrival, 3 necessary safe landing, 2 unnecessary landing, 1 failed flight.

| Method | 4 | 3 | 2 | 1 |
|---|---|---|---|---|
| Conservative rule | 2 | 13 | 15 | 0 |
| Wide-limit rule | 12 | 12 | 3 | 3 |
| Edge AI | 10 | 13 | 7 | 0 |

Edge AI did better than the conservative rule (cumulative link mixed model, odds ratio 4.06, 95% CI 1.47-11.17, Holm-adjusted p = 0.014). It did not differ from the wide-limit rule (odds ratio 0.85, p = 0.76). All three failures of the wide-limit rule were landings just outside the 3 m target radius (3.06, 3.84 and 4.28 m). Neither the conservative rule nor Edge AI had a failed flight. With zero events in 30 scenarios the one-sided 95% upper bound of the failure rate is still 9.5%, so this sample cannot show that the safety condition (at most 5 percentage points more failures than the conservative rule) holds.

The model runs in a median 9.7 µs on the CPU (i7-10750H, single thread), and the ONNX file is 2.7 kB.

## Preliminary study: GNSS outage on the MRS UAV System

Folder: [`preliminary_study/mrs_gnss_outage`](preliminary_study/mrs_gnss_outage)

The ROS 2 version of the [MRS UAV System](https://github.com/ctu-mrs/mrs_uav_system) was run with Gazebo and PX4 SITL in a separate WSL2 distribution (Ubuntu 24.04). While the vehicle was hovering, GNSS was cut by setting the PX4 parameter `SIM_GPS_USED` to 0.

MRS did not notice the loss. The health check of its estimator looks at whether the position message arrives within the set time and at the message delay. The PX4 estimate without GNSS kept arriving on time, so the loss did not show up in this check. The PX4 position estimate drifted and the vehicle fell 8.46 s after the outage. This result comes from a single run.

![Height and horizontal position error after the GNSS outage](preliminary_study/mrs_gnss_outage/figures/mrs_px4_gnss_outage.png)

The upper plot shows the height of the vehicle, the lower one the horizontal position error against the ground truth in Gazebo. The black line marks the outage, the red line the moment the vehicle started to fall.

| Folder | Contents |
|---|---|
| `scripts/` | `setup.sh` installs ROS 2 Jazzy and MRS into the WSL distribution. `mrs_start.sh`, `mrs_wait.sh`, `mrs_status.sh` and `mrs_stop.sh` start the MRS session, wait until it is ready, print its state and close it. `gnss_cut_test.sh` cuts GNSS and watches how MRS reacts. `mrs_scenario.sh` and `scenario_B_config.sh` run outage scenarios on a route. `bag_summary.py` extracts the events from ROS 2 recordings |
| `analysis/` | `ulog_analysis.py` computes the outage metrics from the PX4 flight log and draws the figure: `python ulog_analysis.py log.ulg figure.png` |
| `logs/` | PX4 flight log (`.ulg`) of the run and the logs of the MRS, Gazebo and PX4 components |
| `figures/` | The figure above |

Where the check is in the source code: [`mrs_uav_state_estimators`, commit 1ccd728](https://github.com/ctu-mrs/mrs_uav_state_estimators/tree/1ccd7283f964f78c558d09b78d3a4cc6c5e3bc42), `include/mrs_uav_state_estimators/estimators/correction.h` (`Correction::isMsgComing`) and `config/public/gps_garmin/lat_gps.yaml`.
