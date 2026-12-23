import ControlMsgs
import Foundation
import MoveitMsgs
import Nav2Msgs
import ObjectRecognitionMsgs
import OctomapMsgs
import SwiftROS2CDR
import SwiftROS2Messages
import XCTest

/// The field descriptions and type lists that swift-ros2-gen writes, across packages.
final class MessageDescriptionTests: XCTestCase {
    private static let allTypes: [any (ROS2Message & ROS2DescribedMessage).Type] =
        ControlMsgsMessageTypes.all + MoveitMsgsMessageTypes.all + Nav2MsgsMessageTypes.all
        + ObjectRecognitionMsgsMessageTypes.all + OctomapMsgsMessageTypes.all

    func testTypeListsHoldEveryMessageOnce() {
        let names = Self.allTypes.map { $0.rosTypeName }
        XCTAssertEqual(names.count, 33)
        XCTAssertEqual(Set(names).count, names.count)
        XCTAssertEqual(ControlMsgsMessageTypes.all.map { $0.rosTypeName }, ["control_msgs/msg/GripperCommand"])
        XCTAssertEqual(
            Nav2MsgsMessageTypes.all.map { $0.rosTypeName }, ["nav2_msgs/msg/Particle", "nav2_msgs/msg/ParticleCloud"])
        for type in Self.allTypes {
            XCTAssertEqual(type.rosTypeName, type.typeInfo.typeName)
        }
    }

    /// Every field of every type reads a value, from a message decoded out of zeros.
    func testEveryFieldReadsAValue() throws {
        for type in Self.allTypes {
            let decoder = try CDRDecoder(data: Data([0, 1, 0, 0]) + Data(count: 1 << 16))
            let message = try type.init(from: decoder)
            for (index, field) in type.fields.enumerated() {
                XCTAssertNotNil(message.value(ofFieldAt: index), "\(type.rosTypeName).\(field.name)")
            }
        }
    }

    /// A definition reaches the types of other packages (sensor_msgs, geometry_msgs, std_msgs,
    /// builtin_interfaces) and names each once.
    func testRobotStateDefinitionReachesOtherPackages() {
        let text = RobotState.messageDefinition(for: .jazzy)
        XCTAssertTrue(
            text.hasPrefix(
                "sensor_msgs/JointState joint_state\nsensor_msgs/MultiDOFJointState multi_dof_joint_state\n"))
        let headers = text.split(separator: "\n").filter { $0.hasPrefix("MSG: ") }
        XCTAssertEqual(Set(headers).count, headers.count)
        for name in [
            "MSG: sensor_msgs/JointState", "MSG: std_msgs/Header", "MSG: builtin_interfaces/Time",
            "MSG: moveit_msgs/AttachedCollisionObject", "MSG: moveit_msgs/CollisionObject",
            "MSG: geometry_msgs/Pose", "MSG: trajectory_msgs/JointTrajectory",
        ] {
            XCTAssertTrue(headers.contains(Substring(name)), name)
        }
    }

    /// The definition a recorder stores for `nav2_msgs/msg/ParticleCloud`: its two fields by their
    /// ROS names, then `nav2_msgs/Particle` and the standard types below it, each once.
    func testParticleCloudDefinitionNamesTheParticle() {
        let text = ParticleCloud.messageDefinition(for: .jazzy)
        XCTAssertTrue(text.hasPrefix("std_msgs/Header header\nnav2_msgs/Particle[] particles\n"))
        XCTAssertTrue(text.contains("MSG: nav2_msgs/Particle\ngeometry_msgs/Pose pose\nfloat64 weight\n"))
        let headers = text.split(separator: "\n").filter { $0.hasPrefix("MSG: ") }
        XCTAssertEqual(
            headers,
            [
                "MSG: std_msgs/Header", "MSG: builtin_interfaces/Time", "MSG: nav2_msgs/Particle",
                "MSG: geometry_msgs/Pose", "MSG: geometry_msgs/Point", "MSG: geometry_msgs/Quaternion",
            ])
        for distro in ROS2Distro.allCases {
            XCTAssertEqual(ParticleCloud.messageDefinition(for: distro), text, "\(distro)")
        }
        XCTAssertEqual(ParticleCloud.fields.map(\.name), ["header", "particles"])
        XCTAssertEqual(Particle.fields.map(\.name), ["pose", "weight"])
    }
}
