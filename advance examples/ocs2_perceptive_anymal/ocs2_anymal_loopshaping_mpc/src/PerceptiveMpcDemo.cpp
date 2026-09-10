//
// Created by rgrandia on 31.03.22.
//
// PerceptiveMpcDemo —— 感知 MPC 过障演示（单进程闭环，不走 dummy_mrt 那套 ROS 交互）。
//
// 流程：
//   1. 从 data/<terrain_name> 读 PNG 高程图，terrain_scale 是高度缩放
//   2. 凸平面分割（参数来自 perception yaml）
//   3. SegmentedPlanesTerrainModel + 有符号距离场
//   4. 按 forward_velocity / forward_distance 外推机身参考（可贴地形）
//   5. 步态：1 s STANCE → 若干周期 trot（0.8 s，LF_RH / RF_LH）→ 再 STANCE
//   6. MPC-MRT 以 100 Hz 闭环 rollout 到 finalTime
//   7. 循环发布高程图、平面边界、SDF 点云和机器人轨迹到 RViz
//
// 配置目录按源码相对路径取（__FILE__/../../ocs2_anymal_loopshaping_mpc/config），
// 不是 ament share。launch 把 ocs2_anymal_description 设成 anymal_c URDF。
//
// 本节点不启动 gait/target/motion 命令窗口；过障轨迹在这里算死。
//

#include <fstream>
#include <grid_map_ros/GridMapRosConverter.hpp>
#include <memory>
#include <stdexcept>

#include "rclcpp/rclcpp.hpp"

// Plane segmentation
#include <convex_plane_decomposition/LoadGridmapFromImage.h>
#include <convex_plane_decomposition/PlaneDecompositionPipeline.h>
#include <convex_plane_decomposition_ros/ParameterLoading.h>
#include <convex_plane_decomposition_ros/RosVisualizations.h>

// ocs2_dev
#include <ocs2_mpc/MPC_MRT_Interface.h>
#include <ocs2_oc/oc_data/LoopshapingPrimalSolution.h>
#include <ocs2_ros_interfaces/visualization/VisualizationHelpers.h>

// ocs2_anymal
#include <ocs2_anymal_commands/ReferenceExtrapolation.h>
#include <ocs2_anymal_loopshaping_mpc/AnymalLoopshapingInterface.h>
#include <ocs2_anymal_models/AnymalModels.h>
#include <ocs2_quadruped_interface/QuadrupedVisualizer.h>
#include <ocs2_quadruped_loopshaping_interface/QuadrupedLoopshapingMpc.h>
#include <ocs2_switched_model_interface/core/MotionPhaseDefinition.h>
#include <ocs2_switched_model_interface/core/Rotations.h>
#include <segmented_planes_terrain_model/SegmentedPlanesTerrainModel.h>
#include <segmented_planes_terrain_model/SegmentedPlanesTerrainModelRos.h>

using namespace switched_model;

int main(int argc, char* argv[]) {
  const std::string path(__FILE__);
  const std::string ocs2_anymal =
      path.substr(0, path.find_last_of('/')) + "/../../";
  // 注意：这里用源码树路径，所以 demo 通常要在未 install 隔离的工作空间里跑，
  // 或保证源码目录和编译时一致。
  const std::string taskFolder =
      ocs2_anymal + "ocs2_anymal_loopshaping_mpc/config/";
  const std::string terrainFolder =
      ocs2_anymal + "ocs2_anymal_loopshaping_mpc/data/";

  std::string urdfString = getUrdfString(anymal::AnymalModel::Camel);
  const std::string robotName = "anymal";

  rclcpp::init(argc, argv);
  rclcpp::Node::SharedPtr node =
      rclcpp::Node::make_shared(robotName + "anymal_perceptive_mpc_demo");
  node->declare_parameter("ocs2_anymal_description", "anymal");
  // launch 会把这个参数设成 anymal_c URDF 路径；保持默认 "anymal" 则用 Camel。
  if (const std::string urdfPath =
          node->get_parameter("ocs2_anymal_description").as_string();
      urdfPath != "anymal")
    urdfString = anymal::getUrdfString(urdfPath);
  node->declare_parameter("config_name", "c_series");
  const std::string configName = node->get_parameter("config_name").as_string();

  convex_plane_decomposition::PlaneDecompositionPipeline::Config
      perceptionConfig;
  perceptionConfig.preprocessingParameters =
      convex_plane_decomposition::loadPreprocessingParameters(
          node.get(),
          "/ocs2_anymal_loopshaping_mpc_perceptive_demo/preprocessing/");
  perceptionConfig.contourExtractionParameters =
      convex_plane_decomposition::loadContourExtractionParameters(
          node.get(),
          "/ocs2_anymal_loopshaping_mpc_perceptive_demo/contour_extraction/");
  perceptionConfig.ransacPlaneExtractorParameters =
      convex_plane_decomposition::loadRansacPlaneExtractorParameters(
          node.get(),
          "/ocs2_anymal_loopshaping_mpc_perceptive_demo/"
          "ransac_plane_refinement/");
  perceptionConfig.slidingWindowPlaneExtractorParameters =
      convex_plane_decomposition::loadSlidingWindowPlaneExtractorParameters(
          node.get(),
          "/ocs2_anymal_loopshaping_mpc_perceptive_demo/"
          "sliding_window_plane_extractor/");
  perceptionConfig.postprocessingParameters =
      convex_plane_decomposition::loadPostprocessingParameters(
          node.get(),
          "/ocs2_anymal_loopshaping_mpc_perceptive_demo/postprocessing/");

  auto anymalInterface = anymal::getAnymalLoopshapingInterface(
      urdfString, taskFolder + configName);
  const vector_t initSystemState =
      anymalInterface->getInitialState().head(STATE_DIM);

  // ====== Scenario settings ========
  // walkTime 按距离/速度向上取整到整步态周期。楼梯默认走 8 m，才能下完台阶。
  node->declare_parameter("forward_velocity", 0.5);
  scalar_t forwardVelocity =
      node->get_parameter("forward_velocity").as_double();
  scalar_t gaitDuration{0.8};
  node->declare_parameter("forward_distance", 8.0);
  scalar_t forwardDistance =
      node->get_parameter("forward_distance").as_double();

  scalar_t initTime = 0.0;
  scalar_t stanceTime = 1.0;
  int numGaitCycles =
      std::ceil((forwardDistance / forwardVelocity) / gaitDuration);
  scalar_t walkTime = numGaitCycles * gaitDuration;
  scalar_t finalTime = walkTime + 2 * stanceTime;

  // Load a map。PNG 灰度 → grid_map elevation；heightScale=terrain_scale。
  // 随后把 (0,0) 处高度减掉，让起点附近高程为零。
  const std::string elevationLayer{"elevation"};
  const std::string frameId{"world"};
  node->declare_parameter("terrain_name", "stairs.png");
  std::string terrainFile = node->get_parameter("terrain_name").as_string();
  node->declare_parameter("terrain_scale", 1.28);
  double heightScale = node->get_parameter("terrain_scale").as_double();
  const std::string terrainPath =
      (!terrainFile.empty() && terrainFile.front() == '/') ? terrainFile
                                                           : (terrainFolder + "/" + terrainFile);
  {
    std::ifstream terrainStream(terrainPath);
    if (!terrainStream.good()) {
      throw std::runtime_error("Terrain image not found: " + terrainPath);
    }
  }
  RCLCPP_INFO(node->get_logger(), "Loading terrain %s (scale %.3f m, walk %.1f m at %.2f m/s)",
              terrainPath.c_str(), heightScale, forwardDistance, forwardVelocity);
  auto gridMap = convex_plane_decomposition::loadGridmapFromImage(
      terrainPath, elevationLayer, frameId,
      perceptionConfig.preprocessingParameters.resolution, heightScale);
  gridMap.get(elevationLayer).array() -=
      gridMap.atPosition(elevationLayer, {0., 0.});

  Gait stance;
  stance.duration = stanceTime;
  stance.eventPhases = {};
  stance.modeSequence = {STANCE};

  // 对角小跑：半周期 LF+RH，半周期 RF+LH，周期 0.8 s，没有腾空相。
  Gait gait;
  gait.duration = gaitDuration;
  gait.eventPhases = {0.5};
  gait.modeSequence = {LF_RH, RF_LH};

  GaitSchedule::GaitSequence gaitSequence{stance};
  for (int i = 0; i < numGaitCycles; ++i) {
    gaitSequence.push_back(gait);
  }
  gaitSequence.push_back(stance);

  // Reference trajectory
  node->declare_parameter("adaptReferenceToTerrain", true);
  bool adaptReferenceToTerrain =
      node->get_parameter("adaptReferenceToTerrain").as_bool();

  constexpr double dtRef = 0.1;
  const BaseReferenceHorizon commandHorizon{
      dtRef, static_cast<size_t>(walkTime / dtRef) + 1};
  BaseReferenceCommand command{};
  command.baseHeight = getPositionInOrigin(getBasePose(initSystemState)).z();
  command.yawRate = 0.0;
  command.headingVelocity = forwardVelocity;
  command.lateralVelocity = 0.0;

  // ====== Run the perception pipeline ========
  // 分割结果变成 SegmentedPlanesTerrainModel；SDF 在高程 min/max 外再扩 0.5 m。
  convex_plane_decomposition::PlaneDecompositionPipeline
      planeDecompositionPipeline(perceptionConfig);
  planeDecompositionPipeline.update(grid_map::GridMap(gridMap), elevationLayer);
  auto& planarTerrain = planeDecompositionPipeline.getPlanarTerrain();
  auto terrainModel =
      std::make_unique<SegmentedPlanesTerrainModel>(planarTerrain);

  // Read min-max from elevation map
  constexpr float heightMargin =
      0.5;  // Create SDF till this amount above and below the map.
  const auto& elevationData = gridMap.get(elevationLayer);
  const float minValue = elevationData.minCoeffOfFinites() - heightMargin;
  const float maxValue = elevationData.maxCoeffOfFinites() + heightMargin;
  terrainModel->createSignedDistanceBetween(
      {-1e30, -1e30, minValue},
      {1e30, 1e30, maxValue});  // will project XY range to map limits

  // ====== Generate reference trajectory ========
  // adaptReferenceToTerrain=true 时用高程图外推（考虑名义站宽），否则当水平面。
  const auto& baseToHipInBase =
      anymalInterface->getKinematicModel().baseToLegRootInBaseFrame(0);
  const double nominalStanceWidthInHeading =
      2.0 * (std::abs(baseToHipInBase.x()) + 0.15);
  const double nominalStanceWidthLateral =
      2.0 * (std::abs(baseToHipInBase.y()) + 0.10);

  BaseReferenceState initialBaseState{
      stanceTime, getPositionInOrigin(getBasePose(initSystemState)),
      getOrientation(getBasePose(initSystemState))};

  BaseReferenceTrajectory terrainAdaptedBaseReference;
  if (adaptReferenceToTerrain) {
    terrainAdaptedBaseReference = generateExtrapolatedBaseReference(
        commandHorizon, initialBaseState, command, planarTerrain.gridMap,
        nominalStanceWidthInHeading, nominalStanceWidthLateral);
  } else {
    terrainAdaptedBaseReference = generateExtrapolatedBaseReference(
        commandHorizon, initialBaseState, command, TerrainPlane());
  }

  ocs2::TargetTrajectories targetTrajectories;
  targetTrajectories.timeTrajectory.push_back(initTime);
  targetTrajectories.timeTrajectory.push_back(stanceTime);
  targetTrajectories.stateTrajectory.push_back(initSystemState);
  targetTrajectories.stateTrajectory.push_back(initSystemState);
  targetTrajectories.inputTrajectory.emplace_back(vector_t::Zero(INPUT_DIM));
  targetTrajectories.inputTrajectory.emplace_back(vector_t::Zero(INPUT_DIM));
  for (int k = 0; k < terrainAdaptedBaseReference.time.size(); ++k) {
    targetTrajectories.timeTrajectory.push_back(
        terrainAdaptedBaseReference.time[k]);

    const auto R_WtoB =
        rotationMatrixOriginToBase(terrainAdaptedBaseReference.eulerXyz[k]);

    Eigen::VectorXd costReference(STATE_DIM);
    costReference << terrainAdaptedBaseReference.eulerXyz[k],
        terrainAdaptedBaseReference.positionInWorld[k],
        R_WtoB * terrainAdaptedBaseReference.angularVelocityInWorld[k],
        R_WtoB * terrainAdaptedBaseReference.linearVelocityInWorld[k],
        getJointPositions(initSystemState);
    targetTrajectories.stateTrajectory.push_back(std::move(costReference));
    targetTrajectories.inputTrajectory.emplace_back(vector_t::Zero(INPUT_DIM));
  }
  targetTrajectories.timeTrajectory.push_back(stanceTime + walkTime);
  targetTrajectories.timeTrajectory.push_back(finalTime);
  targetTrajectories.stateTrajectory.push_back(
      targetTrajectories.stateTrajectory.back());
  targetTrajectories.stateTrajectory.push_back(
      targetTrajectories.stateTrajectory.back());
  targetTrajectories.inputTrajectory.emplace_back(vector_t::Zero(INPUT_DIM));
  targetTrajectories.inputTrajectory.emplace_back(vector_t::Zero(INPUT_DIM));

  // ====== Set the scenario to the correct interfaces ========
  auto referenceManager = anymalInterface->getQuadrupedInterface()
                              .getSwitchedModelModeScheduleManagerPtr();

  // Register the terrain model
  referenceManager->getTerrainModel().reset(std::move(terrainModel));

  // Register the gait
  referenceManager->getGaitSchedule()->setGaitSequenceAtTime(gaitSequence,
                                                             initTime);

  // Register the target trajectory
  referenceManager->setTargetTrajectories(targetTrajectories);

  // ====== Create MPC solver ========
  const auto mpcSettings =
      ocs2::mpc::loadSettings(taskFolder + configName + "/task.info");

  std::unique_ptr<ocs2::MPC_BASE> mpcPtr;
  const auto sqpSettings = ocs2::sqp::loadSettings(taskFolder + configName +
                                                   "/multiple_shooting.info");
  switch (anymalInterface->modelSettings().algorithm_) {
    case Algorithm::DDP: {
      const auto ddpSettings =
          ocs2::ddp::loadSettings(taskFolder + configName + "/task.info");
      mpcPtr = getDdpMpc(*anymalInterface, mpcSettings, ddpSettings);
      break;
    }
    case Algorithm::SQP: {
      mpcPtr = getSqpMpc(*anymalInterface, mpcSettings, sqpSettings);
      break;
    }
  }
  ocs2::MPC_MRT_Interface mpcInterface(*mpcPtr);

  std::unique_ptr<ocs2::RolloutBase> rollout(
      anymalInterface->getRollout().clone());

  // ====== Execute the scenario ========
  // 观测是 loopshaping 增广状态；闭环频率 f_mpc=100 Hz，用策略控制器 rollout 一步。
  ocs2::SystemObservation observation;
  observation.time = initTime;
  observation.state = anymalInterface->getInitialState();
  observation.input.setZero(switched_model_loopshaping::INPUT_DIM);

  // Wait for the first policy
  mpcInterface.setCurrentObservation(observation);
  while (!mpcInterface.initialPolicyReceived()) {
    mpcInterface.advanceMpc();
  }

  // run MPC till final time
  ocs2::PrimalSolution closedLoopSolution;
  std::vector<ocs2::PerformanceIndex> performances;
  while (observation.time < finalTime) {
    std::cout << "t: " << observation.time << "\n";
    try {
      scalar_t f_mpc = 100;
      // run MPC at current observation
      mpcInterface.setCurrentObservation(observation);
      mpcInterface.advanceMpc();
      mpcInterface.updatePolicy();

      performances.push_back(mpcInterface.getPerformanceIndices());

      // Evaluate the optimized solution - change to optimal controller
      vector_t tmp;
      mpcInterface.evaluatePolicy(observation.time, observation.state, tmp,
                                  observation.input, observation.mode);
      observation.input = ocs2::LinearInterpolation::interpolate(
          observation.time, mpcInterface.getPolicy().timeTrajectory_,
          mpcInterface.getPolicy().inputTrajectory_);

      closedLoopSolution.timeTrajectory_.push_back(observation.time);
      closedLoopSolution.stateTrajectory_.push_back(observation.state);
      closedLoopSolution.inputTrajectory_.push_back(observation.input);
      if (closedLoopSolution.modeSchedule_.modeSequence.empty()) {
        closedLoopSolution.modeSchedule_.modeSequence.push_back(
            observation.mode);
      } else if (closedLoopSolution.modeSchedule_.modeSequence.back() !=
                 observation.mode) {
        closedLoopSolution.modeSchedule_.modeSequence.push_back(
            observation.mode);
        closedLoopSolution.modeSchedule_.eventTimes.push_back(observation.time -
                                                              0.5 / f_mpc);
      }

      // perform a rollout
      scalar_array_t timeTrajectory;
      size_array_t postEventIndicesStock;
      vector_array_t stateTrajectory, inputTrajectory;
      const scalar_t finalTime = observation.time + 1.0 / f_mpc;
      auto modeschedule = mpcInterface.getPolicy().modeSchedule_;
      rollout->run(observation.time, observation.state, finalTime,
                   mpcInterface.getPolicy().controllerPtr_.get(), modeschedule,
                   timeTrajectory, postEventIndicesStock, stateTrajectory,
                   inputTrajectory);

      observation.time = finalTime;
      observation.state = stateTrajectory.back();
      observation.input.setZero(
          switched_model_loopshaping::INPUT_DIM);  // reset
    } catch (std::exception& e) {
      std::cout << "MPC failed\n";
      std::cout << e.what() << "\n";
      break;
    }
  }
  const auto closedLoopSystemSolution = loopshapingToSystemPrimalSolution(
      closedLoopSolution, *anymalInterface->getLoopshapingDefinition());

  // ====== Print result ==========
  const auto totalCost = std::accumulate(
      performances.cbegin(), performances.cend(), 0.0,
      [](double v, const ocs2::PerformanceIndex& p) { return v + p.cost; });
  const auto totalDynamics =
      std::accumulate(performances.cbegin(), performances.cend(), 0.0,
                      [](double v, const ocs2::PerformanceIndex& p) {
                        return v + std::sqrt(p.dynamicsViolationSSE);
                      });
  const auto maxDynamics =
      std::sqrt(std::max_element(performances.cbegin(), performances.cend(),
                                 [](const ocs2::PerformanceIndex& lhs,
                                    const ocs2::PerformanceIndex& rhs) {
                                   return lhs.dynamicsViolationSSE <
                                          rhs.dynamicsViolationSSE;
                                 })
                    ->dynamicsViolationSSE);
  const auto totalEquality =
      std::accumulate(performances.cbegin(), performances.cend(), 0.0,
                      [](double v, const ocs2::PerformanceIndex& p) {
                        return v + std::sqrt(p.equalityConstraintsSSE);
                      });
  const auto maxEquality =
      std::sqrt(std::max_element(performances.cbegin(), performances.cend(),
                                 [](const ocs2::PerformanceIndex& lhs,
                                    const ocs2::PerformanceIndex& rhs) {
                                   return lhs.equalityConstraintsSSE <
                                          rhs.equalityConstraintsSSE;
                                 })
                    ->equalityConstraintsSSE);

  double achievedWalkTime = observation.time - stanceTime;
  std::cout << "Speed: " << forwardVelocity << "\n";
  std::cout << "Scale: " << heightScale << "\n";
  std::cout << "Completed: "
            << std::min(1.0, (achievedWalkTime / walkTime)) * 100.0 << "\n";
  std::cout << "average Cost: " << totalCost / performances.size() << "\n";
  std::cout << "average Dynamics constr: "
            << totalDynamics / performances.size() << "\n";
  std::cout << "max Dynamics constr: " << maxDynamics << "\n";
  std::cout << "average Equality constr: "
            << totalEquality / performances.size() << "\n";
  std::cout << "max Equality constr: " << maxEquality << "\n";

  // ====== Visualize ==========
  // 之后只发布，不再求解。循环回放闭环轨迹，并刷高程图 / 平面边界 / SDF。
  QuadrupedVisualizer visualizer(anymalInterface->getKinematicModel(),
                                 anymalInterface->getJointNames(),
                                 anymalInterface->getBaseName(), node);
  auto elevationmapPublisher =
      node->create_publisher<grid_map_msgs::msg::GridMap>("elevation_map", 1);
  auto filteredmapPublisher =
      node->create_publisher<grid_map_msgs::msg::GridMap>("filtered_map", 1);
  auto boundaryPublisher =
      node->create_publisher<visualization_msgs::msg::MarkerArray>("boundaries",
                                                                   1);
  auto insetPublisher =
      node->create_publisher<visualization_msgs::msg::MarkerArray>("insets", 1);
  auto distanceFieldPublisher =
      node->create_publisher<sensor_msgs::msg::PointCloud2>(
          "signed_distance_field", 1);

  // Create pointcloud for visualization (terrain model ownership is now with
  // the swing planner
  const auto* sdfPtr = dynamic_cast<const SegmentedPlanesSignedDistanceField*>(
      referenceManager->getSwingTrajectoryPlanner().getSignedDistanceField());
  sensor_msgs::msg::PointCloud2 pointCloud2Msg;
  if (sdfPtr != nullptr) {
    SegmentedPlanesTerrainModelRos::toPointCloud(
        *sdfPtr, pointCloud2Msg, 1, [](float val) { return val <= 0.0F; });
  }

  // Grid map
  grid_map_msgs::msg::GridMap filteredMapMessage =
      *(grid_map::GridMapRosConverter::toMessage(planarTerrain.gridMap));
  grid_map_msgs::msg::GridMap elevationMapMessage =
      *(grid_map::GridMapRosConverter::toMessage(gridMap));

  // Segmentation
  const double lineWidth = 0.005;  // [m] RViz marker size
  auto boundaries = convertBoundariesToRosMarkers(
      planarTerrain.planarRegions, planarTerrain.gridMap.getFrameId(),
      planarTerrain.gridMap.getTimestamp(), lineWidth);
  auto boundaryInsets = convertInsetsToRosMarkers(
      planarTerrain.planarRegions, planarTerrain.gridMap.getFrameId(),
      planarTerrain.gridMap.getTimestamp(), lineWidth);

  rclcpp::Rate rate(1);
  while (rclcpp::ok()) {
    visualizer.publishOptimizedStateTrajectory(
        node->get_clock()->now(), closedLoopSystemSolution.timeTrajectory_,
        closedLoopSystemSolution.stateTrajectory_,
        closedLoopSystemSolution.modeSchedule_);
    visualizer.publishDesiredTrajectory(node->get_clock()->now(),
                                        targetTrajectories);

    filteredmapPublisher->publish(filteredMapMessage);
    elevationmapPublisher->publish(elevationMapMessage);
    boundaryPublisher->publish(boundaries);
    insetPublisher->publish(boundaryInsets);

    if (sdfPtr != nullptr) {
      distanceFieldPublisher->publish(pointCloud2Msg);
    }

    // Visualize the individual execution
    for (size_t k = 0; k < closedLoopSystemSolution.timeTrajectory_.size() - 1;
         k++) {
      double speed = 1.0;
      double frameDuration =
          speed * (closedLoopSystemSolution.timeTrajectory_[k + 1] -
                   closedLoopSystemSolution.timeTrajectory_[k]);
      if (double publishDuration = ocs2::timedExecutionInSeconds([&]() {
            ocs2::SystemObservation system_observation;
            system_observation.time =
                closedLoopSystemSolution.timeTrajectory_[k];
            system_observation.state =
                closedLoopSystemSolution.stateTrajectory_[k];
            system_observation.input =
                closedLoopSystemSolution.inputTrajectory_[k];
            system_observation.mode =
                closedLoopSystemSolution.modeSchedule_.modeAtTime(
                    system_observation.time);
            visualizer.publishObservation(node->get_clock()->now(),
                                          system_observation);
          });
          frameDuration > publishDuration) {
        const rclcpp::Duration duration =
            rclcpp::Duration::from_seconds(frameDuration - publishDuration);
        rclcpp::sleep_for((std::chrono::nanoseconds(duration.nanoseconds())));
      }
    }
    rate.sleep();
  }
}
