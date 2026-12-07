// Public surface for ROS2 code generation helpers.
//
// Keep `syncRos2Commands` exported by name so BlockCanvas's existing
// `import { syncRos2Commands } from "../blocks/ros2-helpers"` keeps working
// after the split into per-domain modules.

export { syncRos2Commands } from "./sync";

export { computePackageData, buildCreatePkgCmd } from "./package";
export {
  generatePublisherCode,
  generateSubscriberCode,
  generateKeyboardTeleopCode,
} from "./pubsub";
export { buildRosRunCmd, generateLaunchFileCode } from "./launch";
export { generateLaneDetectionCode, generateObstacleDetectorCode } from "./perception";
export {
  generatePIDErrorCode,
  generatePIDControllerCode,
  generateVelocityCommandCode,
} from "./control";
export { generateConstantFloatCode } from "./constant_float";
export { generatePurePursuitCode } from "./pure_pursuit";
export { generateSdcsRoadmapCode, resolveSdcsInputs } from "./sdcs_roadmap";
export { resolveFollowerInputs, signalTopic } from "./path_follower";
export { generateLidarCenteringCode } from "./lidar_centering";
export { generateTrafficLightDetectorCode } from "./traffic_light_detector";
export { generatePedestrianDetectorCode } from "./pedestrian_detector";
export { generateLaneletMapCode } from "./lanelet_map";
export { generateRouteGoalCode } from "./route_goal";
export { generateNav2PlannerCode } from "./nav2_planner";
export { generateParkCode } from "./park";
export { generateRouteTrackerCode } from "./route_tracker";
export { generateSteeringControllerCode } from "./steering_controller";
export { generateSpeedReferenceCode } from "./speed_reference";
export { generateSpeedControllerCode } from "./speed_controller";
export { generateVehicleInterfaceCode } from "./vehicle_interface";
export { generateQCarOdometryCode, QCAR2_CPS_TO_MPS } from "./qcar_odometry";
export { generateSteeringCalibrationCode } from "./steering_calibration";
export { generateTfBroadcasterCode, resolveTfParent, tfFrameName } from "./tf_broadcaster";
export { generateSurroundBevCode } from "./surround_bev";
export { generateBevLaneCode } from "./bev_lane";
export { generateLaneLocalizerCode } from "./lane_localizer";
export { generateBevCalibrationCode } from "./bev_calibration";
export { generateQCarTeleopCode } from "./qcar";
export { generateNav2NavigateToPoseCode } from "./nav2";
