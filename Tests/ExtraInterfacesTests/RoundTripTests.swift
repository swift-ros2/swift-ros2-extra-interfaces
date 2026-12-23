import BuiltinInterfaces
import ControlMsgs
import GeometryMsgs
import MapMsgs
import MoveitMsgs
import Nav2Msgs
import NavMsgs
import SensorMsgs
import StdMsgs
import SwiftROS2CDR
import SwiftROS2Messages
import UniqueIdentifierMsgs
import XCTest

final class RoundTripTests: XCTestCase {
    private func roundTrip<T: CDRCodable & Equatable>(_ value: T, file: StaticString = #filePath, line: UInt = #line)
        throws
        -> Data
    {
        let encoder = CDREncoder()
        encoder.writeEncapsulationHeader()
        try value.encode(to: encoder)
        let bytes = encoder.getData()
        XCTAssertEqual(Array(bytes.prefix(4)), [0x00, 0x01, 0x00, 0x00], file: file, line: line)
        let decoded = try T(from: try CDRDecoder(data: bytes))
        XCTAssertEqual(decoded, value, file: file, line: line)
        return bytes
    }

    func testGripperCommand() throws {
        let bytes = try roundTrip(GripperCommand(position: 0.04, maxEffort: 25.5))
        // 4-byte header + two float64.
        XCTAssertEqual(bytes.count, 4 + 16)
    }

    func testGripperCommandActionGoal() throws {
        _ = try roundTrip(GripperCommandAction.Goal(command: GripperCommand(position: 0.02, maxEffort: 10)))
    }

    func testGripperCommandActionResult() throws {
        _ = try roundTrip(
            GripperCommandAction.Result(position: 0.03, effort: 4.5, stalled: true, reachedGoal: false))
    }

    func testGripperCommandActionFeedback() throws {
        _ = try roundTrip(
            GripperCommandAction.Feedback(position: 0.01, effort: 1.25, stalled: false, reachedGoal: true))
    }

    func testServoCommandTypeRequest() throws {
        for command in [
            ServoCommandTypeRequest.JOINT_JOG, ServoCommandTypeRequest.TWIST, ServoCommandTypeRequest.POSE,
        ] {
            let bytes = try roundTrip(ServoCommandTypeRequest(commandType: command))
            XCTAssertEqual(bytes.last, UInt8(bitPattern: command))
        }
    }

    func testServoCommandTypeResponse() throws {
        _ = try roundTrip(ServoCommandTypeResponse(success: true))
        _ = try roundTrip(ServoCommandTypeResponse(success: false))
    }

    func testServoStatusWithNegativeCodeAndNonASCIIMessage() throws {
        let status = ServoStatus(code: ServoStatus.INVALID, message: "特異点 — halt ✓")
        _ = try roundTrip(status)
        XCTAssertEqual(status.code, -1)
    }

    // MARK: - MoveGroup

    /// Every distribution the MoveGroup closure is generated for, plus Rolling (Lyrical shape).
    private let moveGroupDistros: [ROS2Distro] = [.jazzy, .kilted, .lyrical, .rolling]

    @discardableResult
    private func roundTrip<T: CDRCodable & Equatable>(
        _ value: T, distro: ROS2Distro, file: StaticString = #filePath, line: UInt = #line
    ) throws -> Data {
        let encoder = CDREncoder(distro: distro)
        encoder.writeEncapsulationHeader()
        try value.encode(to: encoder)
        let bytes = encoder.getData()
        let decoded = try T(from: try CDRDecoder(data: bytes, distro: distro))
        XCTAssertEqual(decoded, value, "\(distro)", file: file, line: line)
        return bytes
    }

    /// A value whose `smoothnessLevel` survives only where it is encoded.
    private func expected(_ request: MotionPlanRequest, on distro: ROS2Distro) -> MotionPlanRequest {
        var request = request
        if distro < .lyrical { request.smoothnessLevel = 0 }
        return request
    }

    private var goal: MoveGroupAction.Goal {
        let joints = ["panda_joint1", "panda_joint2"].enumerated().map { index, name in
            JointConstraint(
                jointName: name, position: Double(index) * 0.25, toleranceAbove: 0.01, toleranceBelow: 0.01,
                weight: 1.0)
        }
        var startState = RobotState()
        startState.jointState = JointState(name: ["panda_joint1"], position: [0.1])
        startState.isDiff = true
        return MoveGroupAction.Goal(
            request: MotionPlanRequest(
                startState: startState,
                goalConstraints: [Constraints(jointConstraints: joints)],
                groupName: "panda_arm",
                numPlanningAttempts: 3,
                allowedPlanningTime: 5,
                maxVelocityScalingFactor: 0.1,
                maxAccelerationScalingFactor: 0.1,
                smoothnessLevel: 0.5),
            planningOptions: PlanningOptions(planOnly: false, replan: true, replanAttempts: 2))
    }

    func testMoveGroupGoalPerDistribution() throws {
        for distro in moveGroupDistros {
            var value = goal
            value.request = expected(value.request, on: distro)
            try roundTrip(value, distro: distro)
        }
    }

    func testMoveGroupGoalDropsSmoothnessLevelBeforeLyrical() throws {
        for distro in [ROS2Distro.jazzy, .kilted] {
            let encoder = CDREncoder(distro: distro)
            encoder.writeEncapsulationHeader()
            try goal.encode(to: encoder)
            let decoded = try MoveGroupAction.Goal(from: CDRDecoder(data: encoder.getData(), distro: distro))
            XCTAssertEqual(decoded.request.smoothnessLevel, 0)
            XCTAssertEqual(decoded.request.groupName, "panda_arm")
        }
    }

    func testMoveGroupResultAndFeedbackPerDistribution() throws {
        var executed = RobotTrajectory()
        executed.jointTrajectory.jointNames = ["panda_joint1"]
        let result = MoveGroupAction.Result(
            errorCode: MoveItErrorCodes(val: MoveItErrorCodes.SUCCESS, message: "ok", source: "move_group"),
            executedTrajectory: executed, planningTime: 0.125)
        for distro in moveGroupDistros {
            try roundTrip(result, distro: distro)
            try roundTrip(MoveGroupAction.Feedback(state: "MONITOR"), distro: distro)
        }
    }

    func testMoveGroupWrappersPerDistribution() throws {
        let goalId = UniqueIdentifierUUID(uuid: Array(0..<16))
        let result = MoveGroupAction.Result(
            errorCode: MoveItErrorCodes(val: MoveItErrorCodes.PLANNING_FAILED), planningTime: 1.5)
        for distro in moveGroupDistros {
            var value = goal
            value.request = expected(value.request, on: distro)
            try roundTrip(MoveGroup_SendGoal_Request(goalId: goalId, goal: value), distro: distro)
            try roundTrip(
                MoveGroup_SendGoal_Response(accepted: true, stamp: Time(sec: 12, nanosec: 345)), distro: distro)
            try roundTrip(MoveGroup_GetResult_Request(goalId: goalId), distro: distro)
            try roundTrip(MoveGroup_GetResult_Response(status: 4, result: result), distro: distro)
            try roundTrip(
                MoveGroup_FeedbackMessage(goalId: goalId, feedback: MoveGroupAction.Feedback(state: "PLANNING")),
                distro: distro)
        }
    }

    // MARK: - NavigateToPose

    /// The goal Conduit sends: the same fields on every distribution, so the same bytes.
    func testNavigateToPoseGoalRoundTripsOnEveryDistribution() throws {
        let goal = NavigateToPoseAction.Goal(
            pose: PoseStamped(
                header: Header(stamp: Time(sec: 12, nanosec: 345), frameId: "map"),
                pose: Pose(
                    position: Point(x: 1.5, y: -2.25, z: 0),
                    orientation: Quaternion(x: 0, y: 0, z: 0.7071, w: 0.7071))),
            behaviorTree: "")
        let jazzy = try roundTrip(goal, distro: .jazzy)
        for distro in ROS2Distro.allCases {
            XCTAssertEqual(try roundTrip(goal, distro: distro), jazzy, "\(distro)")
        }
    }

    /// Lyrical's nav2_msgs 1.5 adds `position_tracking_error` and `heading_tracking_error` (two
    /// float32 after `distance_remaining`): Lyrical and Rolling carry 8 more bytes than Humble, Jazzy
    /// and Kilted, and the two fields decode as 0 where they are absent.
    func testNavigateToPoseFeedbackHasTheTrackingErrorsFromLyrical() throws {
        let feedback = NavigateToPoseAction.Feedback(
            currentPose: PoseStamped(header: Header(frameId: "map")),
            navigationTime: DurationMsg(sec: 3, nanosec: 500),
            estimatedTimeRemaining: DurationMsg(sec: 7),
            numberOfRecoveries: 1,
            distanceRemaining: 2.5,
            positionTrackingError: 0.125,
            headingTrackingError: 0.25)
        var withoutTrackingErrors = feedback
        withoutTrackingErrors.positionTrackingError = 0
        withoutTrackingErrors.headingTrackingError = 0

        let jazzy = try roundTrip(withoutTrackingErrors, distro: .jazzy)
        for distro in [ROS2Distro.humble, .kilted] {
            XCTAssertEqual(try roundTrip(withoutTrackingErrors, distro: distro), jazzy, "\(distro)")
        }
        let lyrical = try roundTrip(feedback, distro: .lyrical)
        XCTAssertEqual(try roundTrip(feedback, distro: .rolling), lyrical)
        XCTAssertEqual(lyrical.count, jazzy.count + 8)

        let encoder = CDREncoder(distro: .jazzy)
        encoder.writeEncapsulationHeader()
        try feedback.encode(to: encoder)
        XCTAssertEqual(encoder.getData(), jazzy)
        XCTAssertEqual(lyrical.prefix(jazzy.count), jazzy)
        var position = Float(0.125).bitPattern.littleEndian
        var heading = Float(0.25).bitPattern.littleEndian
        XCTAssertEqual(
            lyrical.suffix(8), Data(bytes: &position, count: 4) + Data(bytes: &heading, count: 4))
    }

    /// Humble's result is one `std_msgs/Empty` (a single byte); Jazzy and later carry `error_code`
    /// and `error_msg`, which Humble drops and decodes as 0 and "".
    func testNavigateToPoseResultSplitsHumbleFromJazzy() throws {
        let result = NavigateToPoseAction.Result(
            errorCode: NavigateToPoseAction.Result.TF_ERROR, errorMsg: "TF error")

        let humbleEncoder = CDREncoder(distro: .humble)
        humbleEncoder.writeEncapsulationHeader()
        try result.encode(to: humbleEncoder)
        XCTAssertEqual(Array(humbleEncoder.getData()), [0x00, 0x01, 0x00, 0x00, 0x00])
        let onHumble = try NavigateToPoseAction.Result(
            from: try CDRDecoder(data: humbleEncoder.getData(), distro: .humble))
        XCTAssertEqual(onHumble.errorCode, 0)
        XCTAssertEqual(onHumble.errorMsg, "")
        try roundTrip(NavigateToPoseAction.Result(), distro: .humble)

        var jazzyBytes: Data?
        for distro in [ROS2Distro.jazzy, .kilted, .lyrical, .rolling] {
            let bytes = try roundTrip(result, distro: distro)
            XCTAssertGreaterThan(bytes.count, 5, "\(distro)")
            if let jazzyBytes { XCTAssertEqual(bytes, jazzyBytes, "\(distro)") } else { jazzyBytes = bytes }
        }
    }

    func testNavigateToPoseWrappersPerDistribution() throws {
        let goalId = UniqueIdentifierUUID(uuid: Array(0..<16))
        let goal = NavigateToPoseAction.Goal(
            pose: PoseStamped(header: Header(stamp: Time(sec: 1, nanosec: 2), frameId: "map")), behaviorTree: "")
        let feedback = NavigateToPoseAction.Feedback(
            currentPose: PoseStamped(header: Header(frameId: "map")), numberOfRecoveries: 2, distanceRemaining: 1.5)
        for distro in ROS2Distro.allCases {
            var result = NavigateToPoseAction.Result(errorCode: NavigateToPoseAction.Result.TIMEOUT, errorMsg: "late")
            if distro == .humble { result = NavigateToPoseAction.Result() }
            try roundTrip(NavigateToPose_SendGoal_Request(goalId: goalId, goal: goal), distro: distro)
            try roundTrip(
                NavigateToPose_SendGoal_Response(accepted: true, stamp: Time(sec: 12, nanosec: 345)), distro: distro)
            try roundTrip(NavigateToPose_GetResult_Request(goalId: goalId), distro: distro)
            try roundTrip(NavigateToPose_GetResult_Response(status: 4, result: result), distro: distro)
            try roundTrip(NavigateToPose_FeedbackMessage(goalId: goalId, feedback: feedback), distro: distro)
        }
    }

    // MARK: - ParticleCloud

    /// What AMCL publishes on `particle_cloud`: a header, and a pose and a weight for each particle.
    private var particleCloud: ParticleCloud {
        ParticleCloud(
            header: Header(stamp: Time(sec: 12, nanosec: 345), frameId: "map"),
            particles: [
                Particle(
                    pose: Pose(
                        position: Point(x: 1.5, y: -2.25, z: 0), orientation: Quaternion(x: 0, y: 0, z: 0, w: 1)),
                    weight: 0.75),
                Particle(
                    pose: Pose(position: Point(x: -1, y: 3, z: 0), orientation: Quaternion(x: 0, y: 0, z: 1, w: 0)),
                    weight: 0.25),
            ])
    }

    /// The CDR bytes of `particleCloud`, written out by hand from the ROS definitions:
    /// `nav2_msgs/msg/ParticleCloud` is `std_msgs/Header header` (`int32 sec`, `uint32 nanosec`,
    /// `string frame_id`) and `Particle[] particles`, and `nav2_msgs/msg/Particle` is
    /// `geometry_msgs/Pose pose` (a position of three `float64` and an orientation of four) and
    /// `float64 weight`. The offsets count from the end of the 4-byte encapsulation header, which is
    /// where CDR alignment starts.
    private let particleCloudBytes: [UInt8] = [
        0x00, 0x01, 0x00, 0x00,  // encapsulation header: CDR, little-endian
        0x0c, 0x00, 0x00, 0x00,  // 0: header.stamp.sec = 12
        0x59, 0x01, 0x00, 0x00,  // 4: header.stamp.nanosec = 345
        0x04, 0x00, 0x00, 0x00,  // 8: header.frame_id, 4 bytes with its NUL
        0x6d, 0x61, 0x70, 0x00,  // 12: "map"
        0x02, 0x00, 0x00, 0x00,  // 16: particles, 2 elements
        0x00, 0x00, 0x00, 0x00,  // 20: padding, a float64 starts at a multiple of 8
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xf8, 0x3f,  // 24: particles[0].pose.position.x = 1.5
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x02, 0xc0,  // 32: particles[0].pose.position.y = -2.25
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  // 40: particles[0].pose.position.z = 0
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  // 48: particles[0].pose.orientation.x = 0
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  // 56: particles[0].pose.orientation.y = 0
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  // 64: particles[0].pose.orientation.z = 0
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xf0, 0x3f,  // 72: particles[0].pose.orientation.w = 1
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xe8, 0x3f,  // 80: particles[0].weight = 0.75
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xf0, 0xbf,  // 88: particles[1].pose.position.x = -1
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x08, 0x40,  // 96: particles[1].pose.position.y = 3
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  // 104: particles[1].pose.position.z = 0
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  // 112: particles[1].pose.orientation.x = 0
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  // 120: particles[1].pose.orientation.y = 0
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xf0, 0x3f,  // 128: particles[1].pose.orientation.z = 1
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  // 136: particles[1].pose.orientation.w = 0
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xd0, 0x3f,  // 144: particles[1].weight = 0.25
    ]

    /// The hand-written bytes decode to the message and the message encodes to the same bytes, with
    /// the codecs of every distribution: the two definitions are the same on all of them.
    func testParticleCloudGoldenBytes() throws {
        XCTAssertEqual(particleCloudBytes.count, 4 + 24 + 2 * 64)
        XCTAssertEqual(try ParticleCloud(from: try CDRDecoder(data: Data(particleCloudBytes))), particleCloud)
        XCTAssertEqual(Array(try roundTrip(particleCloud)), particleCloudBytes)
        for distro in ROS2Distro.allCases {
            let decoder = try CDRDecoder(data: Data(particleCloudBytes), distro: distro)
            XCTAssertEqual(try ParticleCloud(from: decoder), particleCloud, "\(distro)")
            XCTAssertEqual(Array(try roundTrip(particleCloud, distro: distro)), particleCloudBytes, "\(distro)")
        }
    }

    /// A cloud without particles ends at its sequence count (the same header, then 0): no padding
    /// follows it. One `Particle` is eight `float64`, the bytes 24 to 88 of the cloud above.
    func testParticleCloudWithoutParticlesAndOneParticle() throws {
        let empty = ParticleCloud(header: particleCloud.header)
        XCTAssertEqual(Array(try roundTrip(empty)), Array(particleCloudBytes.prefix(20)) + [0x00, 0x00, 0x00, 0x00])
        let particle = try roundTrip(particleCloud.particles[0])
        XCTAssertEqual(Array(particle), [0x00, 0x01, 0x00, 0x00] + particleCloudBytes[28..<92])
    }

    // MARK: - map_msgs

    /// A costmap update of 3 by 2 cells in a local costmap's frame.
    private var occupancyGridUpdate: OccupancyGridUpdate {
        OccupancyGridUpdate(
            header: Header(stamp: Time(sec: 12, nanosec: 345), frameId: "odom"),
            x: -3, y: 4, width: 3, height: 2, data: [0, 100, -1, 50, 99, 1])
    }

    /// The CDR bytes of `occupancyGridUpdate`, written out by hand from the ROS definition of
    /// `map_msgs/msg/OccupancyGridUpdate`: `std_msgs/Header header` (`int32 sec`, `uint32 nanosec`,
    /// `string frame_id`), `int32 x`, `int32 y`, `uint32 width`, `uint32 height` and `int8[] data`.
    /// The offsets count from the end of the 4-byte encapsulation header, which is where CDR
    /// alignment starts.
    private let occupancyGridUpdateBytes: [UInt8] = [
        0x00, 0x01, 0x00, 0x00,  // encapsulation header: CDR, little-endian
        0x0c, 0x00, 0x00, 0x00,  // 0: header.stamp.sec = 12
        0x59, 0x01, 0x00, 0x00,  // 4: header.stamp.nanosec = 345
        0x05, 0x00, 0x00, 0x00,  // 8: header.frame_id, 5 bytes with its NUL
        0x6f, 0x64, 0x6f, 0x6d, 0x00,  // 12: "odom"
        0x00, 0x00, 0x00,  // 17: padding, an int32 starts at a multiple of 4
        0xfd, 0xff, 0xff, 0xff,  // 20: x = -3
        0x04, 0x00, 0x00, 0x00,  // 24: y = 4
        0x03, 0x00, 0x00, 0x00,  // 28: width = 3
        0x02, 0x00, 0x00, 0x00,  // 32: height = 2
        0x06, 0x00, 0x00, 0x00,  // 36: data, 6 elements
        0x00, 0x64, 0xff, 0x32, 0x63, 0x01,  // 40: data = 0, 100, -1, 50, 99, 1
    ]

    /// The hand-written bytes decode to the message and the message encodes to the same bytes, with
    /// the codecs of every distribution: the definition is the same on all of them.
    func testOccupancyGridUpdateGoldenBytes() throws {
        XCTAssertEqual(occupancyGridUpdateBytes.count, 4 + 46)
        XCTAssertEqual(
            try OccupancyGridUpdate(from: try CDRDecoder(data: Data(occupancyGridUpdateBytes))), occupancyGridUpdate)
        XCTAssertEqual(Array(try roundTrip(occupancyGridUpdate)), occupancyGridUpdateBytes)
        for distro in ROS2Distro.allCases {
            let decoder = try CDRDecoder(data: Data(occupancyGridUpdateBytes), distro: distro)
            XCTAssertEqual(try OccupancyGridUpdate(from: decoder), occupancyGridUpdate, "\(distro)")
            XCTAssertEqual(
                Array(try roundTrip(occupancyGridUpdate, distro: distro)), occupancyGridUpdateBytes, "\(distro)")
        }
    }

    /// An update without cells ends at its sequence count: the same bytes up to `y`, then `width`,
    /// `height` and the count, all 0.
    func testOccupancyGridUpdateWithoutCells() throws {
        let update = OccupancyGridUpdate(header: occupancyGridUpdate.header, x: -3, y: 4)
        XCTAssertEqual(
            Array(try roundTrip(update)), Array(occupancyGridUpdateBytes.prefix(32)) + [UInt8](repeating: 0, count: 12))
    }

    /// Round-trips `value` with the codecs of every distribution, which must all write the same
    /// bytes, and returns them.
    @discardableResult
    private func roundTripOnEveryDistribution<T: CDRCodable & Equatable>(
        _ value: T, file: StaticString = #filePath, line: UInt = #line
    ) throws -> Data {
        let jazzy = try roundTrip(value, distro: .jazzy, file: file, line: line)
        for distro in ROS2Distro.allCases {
            let bytes = try roundTrip(value, distro: distro, file: file, line: line)
            XCTAssertEqual(bytes, jazzy, "\(distro)", file: file, line: line)
        }
        return jazzy
    }

    /// A cloud of two points with one `float32` field.
    private var pointCloud: PointCloud2 {
        PointCloud2(
            header: Header(frameId: "map"), height: 1, width: 2,
            fields: [PointField(name: "x", offset: 0, datatype: PointField.FLOAT32, count: 1)],
            pointStep: 4, rowStep: 8, data: [0, 0, 128, 63, 0, 0, 0, 64], isDense: true)
    }

    /// A map of 3 by 1 cells.
    private var occupancyGrid: OccupancyGrid {
        OccupancyGrid(
            header: Header(frameId: "map"),
            info: MapMetaData(
                resolution: 0.05, width: 3, height: 1, origin: Pose(position: Point(x: -1, y: -2, z: 0))),
            data: [0, 100, -1])
    }

    /// `header` (16 bytes with "map"), `uint32 type`, then the cloud: its header (16), `height`,
    /// `width`, one `PointField` ("x" and 2 bytes of padding, `offset`, `datatype` and 3 of padding,
    /// `count`), `is_bigendian` and 3 of padding, `point_step`, `row_step`, 8 bytes of `data` after
    /// their count, and `is_dense`: 93 bytes.
    func testPointCloud2UpdateRoundTripsOnEveryDistribution() throws {
        let update = PointCloud2Update(
            header: Header(frameId: "map"), type: PointCloud2Update.DELETE, points: pointCloud)
        let bytes = try roundTripOnEveryDistribution(update)
        XCTAssertEqual(bytes.count, 4 + 93)
        // `type` follows the 16-byte header.
        XCTAssertEqual(Array(bytes[20..<24]), [0x01, 0x00, 0x00, 0x00])
        try roundTripOnEveryDistribution(PointCloud2Update())
    }

    /// The map's three `int8` cells end at byte 103, so one byte of padding precedes `min_z` and
    /// `max_z`, the last 16 of the 120 bytes.
    func testProjectedMapRoundTripsOnEveryDistribution() throws {
        let bytes = try roundTripOnEveryDistribution(ProjectedMap(map: occupancyGrid, minZ: 0.5, maxZ: 1.5))
        XCTAssertEqual(bytes.count, 4 + 120)
        XCTAssertEqual(
            Array(bytes.suffix(20)),
            [
                0x00, 0x64, 0xff,  // map.data = 0, 100, -1
                0x00,  // padding, a float64 starts at a multiple of 8
                0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xe0, 0x3f,  // min_z = 0.5
                0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xf8, 0x3f,  // max_z = 1.5
            ])
    }

    /// `frame_id` ("map", 8 bytes with its length) and six `float64`.
    func testProjectedMapInfoRoundTripsOnEveryDistribution() throws {
        let info = ProjectedMapInfo(frameId: "map", x: 1, y: 2, width: 3, height: 4, minZ: 0.5, maxZ: 1.5)
        XCTAssertEqual(try roundTripOnEveryDistribution(info).count, 4 + 8 + 6 * 8)
        try roundTripOnEveryDistribution(ProjectedMapInfo())
    }

    func testMapMsgsServicesRoundTripOnEveryDistribution() throws {
        let info = ProjectedMapInfo(frameId: "odom", x: 1, y: 2, width: 3, height: 4, minZ: 0.5, maxZ: 1.5)
        XCTAssertEqual(try roundTripOnEveryDistribution(GetMapROIRequest(x: 1, y: 2, lX: 3, lY: 4)).count, 4 + 4 * 8)
        try roundTripOnEveryDistribution(GetMapROIResponse(subMap: occupancyGrid))
        try roundTripOnEveryDistribution(GetPointMapResponse(map: pointCloud))
        let volume = GetPointMapROIRequest(x: 1, y: 2, z: 3, r: 0.5, lX: 4, lY: 5, lZ: 6)
        XCTAssertEqual(try roundTripOnEveryDistribution(volume).count, 4 + 7 * 8)
        try roundTripOnEveryDistribution(GetPointMapROIResponse(subMap: pointCloud))
        try roundTripOnEveryDistribution(ProjectedMapsInfoRequest(projectedMapsInfo: [info, ProjectedMapInfo()]))
        try roundTripOnEveryDistribution(SetMapProjectionsResponse(projectedMapsInfo: [info]))
    }

    /// A request or a response without fields is one byte on the wire, the
    /// `structure_needs_at_least_one_member` that rosidl gives an empty structure.
    func testMapMsgsServiceHalvesWithoutFieldsAreOneByte() throws {
        let oneByte: [UInt8] = [0x00, 0x01, 0x00, 0x00, 0x00]
        XCTAssertEqual(Array(try roundTripOnEveryDistribution(GetPointMapRequest())), oneByte)
        XCTAssertEqual(Array(try roundTripOnEveryDistribution(ProjectedMapsInfoResponse())), oneByte)
        XCTAssertEqual(Array(try roundTripOnEveryDistribution(SetMapProjectionsRequest())), oneByte)
    }
}
