import ControlMsgs
import GeometryMsgs
import MapMsgs
import MoveitMsgs
import Nav2Msgs
import NavMsgs
import ObjectRecognitionMsgs
import OctomapMsgs
import SensorMsgs
import StdMsgs
import SwiftROS2Messages
import XCTest

/// The names, field labels and constants Conduit binds. A regeneration that changes one must fail here.
final class ContractTests: XCTestCase {
    func testGripperCommandNames() {
        XCTAssertEqual(GripperCommand.typeInfo.typeName, "control_msgs/msg/GripperCommand")
        XCTAssertEqual(GripperCommandAction.typeInfo.actionName, "control_msgs/action/GripperCommand")
        let command = GripperCommand(position: 1.5, maxEffort: 2.5)
        XCTAssertEqual(command.position, 1.5)
        XCTAssertEqual(command.maxEffort, 2.5)
        XCTAssertEqual(GripperCommandAction.Goal(command: command).command, command)
    }

    func testServoCommandTypeNames() {
        let info = ServoCommandTypeSrv.typeInfo
        XCTAssertEqual(info.serviceName, "moveit_msgs/srv/ServoCommandType")
        XCTAssertEqual(info.requestTypeName, "moveit_msgs/srv/ServoCommandType_Request")
        XCTAssertEqual(info.responseTypeName, "moveit_msgs/srv/ServoCommandType_Response")
        XCTAssertEqual(ServoCommandTypeRequest(commandType: 2).commandType, 2)
        XCTAssertTrue(ServoCommandTypeResponse(success: true).success)
    }

    func testServoStatusName() {
        XCTAssertEqual(ServoStatus.typeInfo.typeName, "moveit_msgs/msg/ServoStatus")
        let status = ServoStatus(code: 3, message: "m")
        XCTAssertEqual(status.code, 3)
        XCTAssertEqual(status.message, "m")
    }

    func testServoCommandTypeRequestConstants() {
        XCTAssertEqual(ServoCommandTypeRequest.JOINT_JOG, 0)
        XCTAssertEqual(ServoCommandTypeRequest.TWIST, 1)
        XCTAssertEqual(ServoCommandTypeRequest.POSE, 2)
    }

    func testServoStatusConstants() {
        XCTAssertEqual(ServoStatus.INVALID, -1)
        XCTAssertEqual(ServoStatus.NO_WARNING, 0)
        XCTAssertEqual(ServoStatus.DECELERATE_FOR_APPROACHING_SINGULARITY, 1)
        XCTAssertEqual(ServoStatus.HALT_FOR_SINGULARITY, 2)
        XCTAssertEqual(ServoStatus.DECELERATE_FOR_LEAVING_SINGULARITY, 3)
        XCTAssertEqual(ServoStatus.DECELERATE_FOR_COLLISION, 4)
        XCTAssertEqual(ServoStatus.HALT_FOR_COLLISION, 5)
        XCTAssertEqual(ServoStatus.JOINT_BOUND, 6)
    }

    func testMoveGroupNames() {
        let info = MoveGroupAction.typeInfo
        XCTAssertEqual(info.actionName, "moveit_msgs/action/MoveGroup")
        XCTAssertEqual(MoveGroup_SendGoal_Request.typeInfo.typeName, "moveit_msgs/action/MoveGroup_SendGoal_Request")
        XCTAssertEqual(
            MoveGroup_SendGoal_Response.typeInfo.typeName, "moveit_msgs/action/MoveGroup_SendGoal_Response")
        XCTAssertEqual(
            MoveGroup_GetResult_Request.typeInfo.typeName, "moveit_msgs/action/MoveGroup_GetResult_Request")
        XCTAssertEqual(
            MoveGroup_GetResult_Response.typeInfo.typeName, "moveit_msgs/action/MoveGroup_GetResult_Response")
        XCTAssertEqual(MoveGroup_FeedbackMessage.typeInfo.typeName, "moveit_msgs/action/MoveGroup_FeedbackMessage")
        XCTAssertEqual(MotionPlanRequest.typeInfo.typeName, "moveit_msgs/msg/MotionPlanRequest")
        XCTAssertEqual(PlanningOptions.typeInfo.typeName, "moveit_msgs/msg/PlanningOptions")
        XCTAssertEqual(Constraints.typeInfo.typeName, "moveit_msgs/msg/Constraints")
        XCTAssertEqual(JointConstraint.typeInfo.typeName, "moveit_msgs/msg/JointConstraint")
        XCTAssertEqual(MoveItErrorCodes.typeInfo.typeName, "moveit_msgs/msg/MoveItErrorCodes")
        XCTAssertEqual(ObjectType.typeInfo.typeName, "object_recognition_msgs/msg/ObjectType")
        XCTAssertEqual(Octomap.typeInfo.typeName, "octomap_msgs/msg/Octomap")
        XCTAssertEqual(OctomapWithPose.typeInfo.typeName, "octomap_msgs/msg/OctomapWithPose")
    }

    /// The joint-space goal Conduit sends: one `JointConstraint` per joint, scaling factors and
    /// `planOnly`.
    func testMoveGroupGoalLabels() {
        let joint = JointConstraint(
            jointName: "panda_joint1", position: 0.5, toleranceAbove: 0.01, toleranceBelow: 0.02, weight: 1.0)
        XCTAssertEqual(joint.jointName, "panda_joint1")
        XCTAssertEqual(joint.position, 0.5)
        XCTAssertEqual(joint.toleranceAbove, 0.01)
        XCTAssertEqual(joint.toleranceBelow, 0.02)
        XCTAssertEqual(joint.weight, 1.0)
        let request = MotionPlanRequest(
            goalConstraints: [Constraints(name: "joints", jointConstraints: [joint])],
            pipelineId: "ompl",
            plannerId: "RRTConnect",
            groupName: "panda_arm",
            numPlanningAttempts: 5,
            allowedPlanningTime: 2.5,
            maxVelocityScalingFactor: 0.2,
            maxAccelerationScalingFactor: 0.3,
            smoothnessLevel: 0.5)
        XCTAssertEqual(request.goalConstraints.first?.jointConstraints, [joint])
        XCTAssertEqual(request.pipelineId, "ompl")
        XCTAssertEqual(request.plannerId, "RRTConnect")
        XCTAssertEqual(request.groupName, "panda_arm")
        XCTAssertEqual(request.numPlanningAttempts, 5)
        XCTAssertEqual(request.allowedPlanningTime, 2.5)
        XCTAssertEqual(request.maxVelocityScalingFactor, 0.2)
        XCTAssertEqual(request.maxAccelerationScalingFactor, 0.3)
        XCTAssertEqual(request.smoothnessLevel, 0.5)
        let goal = MoveGroupAction.Goal(request: request, planningOptions: PlanningOptions(planOnly: false))
        XCTAssertEqual(goal.request, request)
        XCTAssertFalse(goal.planningOptions.planOnly)

        let result = MoveGroupAction.Result(
            errorCode: MoveItErrorCodes(val: MoveItErrorCodes.SUCCESS), planningTime: 0.75)
        XCTAssertEqual(result.errorCode.val, MoveItErrorCodes.SUCCESS)
        XCTAssertEqual(result.planningTime, 0.75)
        XCTAssertEqual(result.plannedTrajectory, RobotTrajectory())
        XCTAssertEqual(result.executedTrajectory, RobotTrajectory())
        XCTAssertEqual(result.trajectoryStart, RobotState())
        XCTAssertEqual(MoveGroupAction.Feedback(state: "PLANNING").state, "PLANNING")
    }

    /// The goal Conduit sends to Nav2 and the result fields it reads.
    func testNavigateToPoseNames() {
        XCTAssertEqual(NavigateToPoseAction.typeInfo.actionName, "nav2_msgs/action/NavigateToPose")
        XCTAssertEqual(
            NavigateToPose_SendGoal_Request.typeInfo.typeName, "nav2_msgs/action/NavigateToPose_SendGoal_Request")
        XCTAssertEqual(
            NavigateToPose_FeedbackMessage.typeInfo.typeName, "nav2_msgs/action/NavigateToPose_FeedbackMessage")
        let goal = NavigateToPoseAction.Goal(
            pose: PoseStamped(header: Header(frameId: "map"), pose: Pose()), behaviorTree: "")
        XCTAssertEqual(goal.pose.header.frameId, "map")
        XCTAssertEqual(goal.behaviorTree, "")
        let result = NavigateToPoseAction.Result(
            errorCode: NavigateToPoseAction.Result.TF_ERROR, errorMsg: "TF error")
        XCTAssertEqual(result.errorCode, 9002)
        XCTAssertEqual(result.errorMsg, "TF error")
    }

    func testNavigateToPoseResultConstants() {
        XCTAssertEqual(NavigateToPoseAction.Result.NONE, 0)
        XCTAssertEqual(NavigateToPoseAction.Result.UNKNOWN, 9000)
        XCTAssertEqual(NavigateToPoseAction.Result.FAILED_TO_LOAD_BEHAVIOR_TREE, 9001)
        XCTAssertEqual(NavigateToPoseAction.Result.TF_ERROR, 9002)
        XCTAssertEqual(NavigateToPoseAction.Result.TIMEOUT, 9003)
        XCTAssertEqual(NavigateToPoseAction.Result.GOAL_REJECTED, 1)
        XCTAssertEqual(NavigateToPoseAction.Result.SEND_GOAL_FAILURE, 2)
    }

    /// AMCL's particles as a map view reads them: the cloud's frame, and a pose and a weight for
    /// each particle.
    func testParticleCloudNames() {
        XCTAssertEqual(ParticleCloud.typeInfo.typeName, "nav2_msgs/msg/ParticleCloud")
        XCTAssertEqual(Particle.typeInfo.typeName, "nav2_msgs/msg/Particle")
        let particle = Particle(
            pose: Pose(position: Point(x: 1.5, y: -2.25, z: 0), orientation: Quaternion(x: 0, y: 0, z: 0, w: 1)),
            weight: 0.125)
        XCTAssertEqual(particle.pose.position.x, 1.5)
        XCTAssertEqual(particle.pose.position.y, -2.25)
        XCTAssertEqual(particle.pose.orientation.w, 1)
        XCTAssertEqual(particle.weight, 0.125)
        let cloud = ParticleCloud(header: Header(frameId: "map"), particles: [particle, Particle()])
        XCTAssertEqual(cloud.header.frameId, "map")
        XCTAssertEqual(cloud.particles, [particle, Particle()])
        XCTAssertEqual(ParticleCloud().particles, [])
    }

    /// A costmap update as a map view applies it: the corner of the patch in cells, its size and
    /// its cells in row-major order.
    func testOccupancyGridUpdateNames() {
        XCTAssertEqual(OccupancyGridUpdate.typeInfo.typeName, "map_msgs/msg/OccupancyGridUpdate")
        let update = OccupancyGridUpdate(
            header: Header(frameId: "map"), x: -3, y: 4, width: 2, height: 1, data: [0, 100])
        XCTAssertEqual(update.header.frameId, "map")
        XCTAssertEqual(update.x, -3)
        XCTAssertEqual(update.y, 4)
        XCTAssertEqual(update.width, 2)
        XCTAssertEqual(update.height, 1)
        XCTAssertEqual(update.data, [0, 100])
    }

    func testMapMsgsMessageNames() {
        XCTAssertEqual(PointCloud2Update.typeInfo.typeName, "map_msgs/msg/PointCloud2Update")
        XCTAssertEqual(ProjectedMap.typeInfo.typeName, "map_msgs/msg/ProjectedMap")
        XCTAssertEqual(ProjectedMapInfo.typeInfo.typeName, "map_msgs/msg/ProjectedMapInfo")

        let update = PointCloud2Update(
            header: Header(frameId: "map"), type: PointCloud2Update.DELETE, points: PointCloud2(width: 3))
        XCTAssertEqual(update.header.frameId, "map")
        XCTAssertEqual(update.type, 1)
        XCTAssertEqual(update.points.width, 3)

        let map = ProjectedMap(map: OccupancyGrid(data: [0, 100]), minZ: 0.5, maxZ: 1.5)
        XCTAssertEqual(map.map.data, [0, 100])
        XCTAssertEqual(map.minZ, 0.5)
        XCTAssertEqual(map.maxZ, 1.5)

        let info = ProjectedMapInfo(frameId: "map", x: 1, y: 2, width: 3, height: 4, minZ: 0.5, maxZ: 1.5)
        XCTAssertEqual(info.frameId, "map")
        XCTAssertEqual([info.x, info.y, info.width, info.height, info.minZ, info.maxZ], [1, 2, 3, 4, 0.5, 1.5])
    }

    func testPointCloud2UpdateConstants() {
        XCTAssertEqual(PointCloud2Update.ADD, 0)
        XCTAssertEqual(PointCloud2Update.DELETE, 1)
    }

    func testMapMsgsServiceNames() {
        let services: [(info: ROS2ServiceTypeInfo, name: String)] = [
            (GetMapROISrv.typeInfo, "GetMapROI"), (GetPointMapSrv.typeInfo, "GetPointMap"),
            (GetPointMapROISrv.typeInfo, "GetPointMapROI"), (ProjectedMapsInfoSrv.typeInfo, "ProjectedMapsInfo"),
            (SetMapProjectionsSrv.typeInfo, "SetMapProjections"),
        ]
        for (info, name) in services {
            XCTAssertEqual(info.serviceName, "map_msgs/srv/\(name)")
            XCTAssertEqual(info.requestTypeName, "map_msgs/srv/\(name)_Request")
            XCTAssertEqual(info.responseTypeName, "map_msgs/srv/\(name)_Response")
        }
        XCTAssertEqual(GetMapROIRequest.typeInfo.typeName, "map_msgs/srv/GetMapROI_Request")
        XCTAssertEqual(SetMapProjectionsResponse.typeInfo.typeName, "map_msgs/srv/SetMapProjections_Response")
    }

    /// The region of interest of the two ROI services (`l_x`, `l_y` and `l_z` are `lX`, `lY` and
    /// `lZ`) and the maps they answer with.
    func testMapMsgsServiceLabels() {
        let region = GetMapROIRequest(x: 1, y: 2, lX: 3, lY: 4)
        XCTAssertEqual([region.x, region.y, region.lX, region.lY], [1, 2, 3, 4])
        XCTAssertEqual(GetMapROIResponse(subMap: OccupancyGrid(data: [50])).subMap.data, [50])

        let volume = GetPointMapROIRequest(x: 1, y: 2, z: 3, r: 0, lX: 4, lY: 5, lZ: 6)
        XCTAssertEqual([volume.x, volume.y, volume.z, volume.r], [1, 2, 3, 0])
        XCTAssertEqual([volume.lX, volume.lY, volume.lZ], [4, 5, 6])
        XCTAssertEqual(GetPointMapROIResponse(subMap: PointCloud2(width: 7)).subMap.width, 7)
        XCTAssertEqual(GetPointMapResponse(map: PointCloud2(height: 2)).map.height, 2)

        let info = ProjectedMapInfo(frameId: "map", minZ: 0.5, maxZ: 1.5)
        XCTAssertEqual(ProjectedMapsInfoRequest(projectedMapsInfo: [info]).projectedMapsInfo, [info])
        XCTAssertEqual(SetMapProjectionsResponse(projectedMapsInfo: [info]).projectedMapsInfo, [info])
        XCTAssertEqual(GetPointMapRequest(), GetPointMapSrv.Request())
        XCTAssertEqual(ProjectedMapsInfoResponse(), ProjectedMapsInfoSrv.Response())
        XCTAssertEqual(SetMapProjectionsRequest(), SetMapProjectionsSrv.Request())
    }

    func testMoveItErrorCodesConstants() {
        XCTAssertEqual(MoveItErrorCodes.UNDEFINED, 0)
        XCTAssertEqual(MoveItErrorCodes.SUCCESS, 1)
        XCTAssertEqual(MoveItErrorCodes.FAILURE, 99999)
        XCTAssertEqual(MoveItErrorCodes.PLANNING_FAILED, -1)
        XCTAssertEqual(MoveItErrorCodes.INVALID_MOTION_PLAN, -2)
        XCTAssertEqual(MoveItErrorCodes.CONTROL_FAILED, -4)
        XCTAssertEqual(MoveItErrorCodes.TIMED_OUT, -6)
        XCTAssertEqual(MoveItErrorCodes.PREEMPTED, -7)
        XCTAssertEqual(MoveItErrorCodes.START_STATE_IN_COLLISION, -10)
        XCTAssertEqual(MoveItErrorCodes.GOAL_IN_COLLISION, -12)
        XCTAssertEqual(MoveItErrorCodes.GOAL_CONSTRAINTS_VIOLATED, -14)
        XCTAssertEqual(MoveItErrorCodes.INVALID_GROUP_NAME, -15)
        XCTAssertEqual(MoveItErrorCodes.INVALID_GOAL_CONSTRAINTS, -16)
        XCTAssertEqual(MoveItErrorCodes.NO_IK_SOLUTION, -31)
    }
}
