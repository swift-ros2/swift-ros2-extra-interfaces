import ControlMsgs
import Foundation
import MapMsgs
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
        ControlMsgsMessageTypes.all + MapMsgsMessageTypes.all + MoveitMsgsMessageTypes.all
        + Nav2MsgsMessageTypes.all + ObjectRecognitionMsgsMessageTypes.all + OctomapMsgsMessageTypes.all

    func testTypeListsHoldEveryMessageOnce() {
        let names = Self.allTypes.map { $0.rosTypeName }
        XCTAssertEqual(names.count, 37)
        XCTAssertEqual(Set(names).count, names.count)
        XCTAssertEqual(ControlMsgsMessageTypes.all.map { $0.rosTypeName }, ["control_msgs/msg/GripperCommand"])
        XCTAssertEqual(
            MapMsgsMessageTypes.all.map { $0.rosTypeName },
            [
                "map_msgs/msg/OccupancyGridUpdate", "map_msgs/msg/PointCloud2Update", "map_msgs/msg/ProjectedMap",
                "map_msgs/msg/ProjectedMapInfo",
            ])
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

    /// The whole definition of `map_msgs/msg/OccupancyGridUpdate`, the same for every distribution.
    func testOccupancyGridUpdateDefinition() {
        let separator = String(repeating: "=", count: 80) + "\n"
        let expected =
            "std_msgs/Header header\nint32 x\nint32 y\nuint32 width\nuint32 height\nint8[] data\n"
            + separator + "MSG: std_msgs/Header\nbuiltin_interfaces/Time stamp\nstring frame_id\n"
            + separator + "MSG: builtin_interfaces/Time\nint32 sec\nuint32 nanosec\n"
        for distro in ROS2Distro.allCases {
            XCTAssertEqual(OccupancyGridUpdate.messageDefinition(for: distro), expected, "\(distro)")
        }
    }

    /// Constants come first in a definition, and a service request or response describes its
    /// fields by their ROS names (`l_x`, not `lX`).
    func testMapMsgsConstantsAndServiceFields() {
        XCTAssertTrue(
            PointCloud2Update.messageDefinition(for: .jazzy).hasPrefix(
                "uint32 ADD=0\nuint32 DELETE=1\nstd_msgs/Header header\nuint32 type\nsensor_msgs/PointCloud2 points\n"))
        XCTAssertEqual(PointCloud2Update.constants.map(\.name), ["ADD", "DELETE"])
        XCTAssertEqual(ProjectedMap.fields.map(\.name), ["map", "min_z", "max_z"])
        XCTAssertEqual(
            ProjectedMapInfo.fields.map(\.name), ["frame_id", "x", "y", "width", "height", "min_z", "max_z"])
        XCTAssertEqual(GetMapROIRequest.fields.map(\.name), ["x", "y", "l_x", "l_y"])
        XCTAssertEqual(GetMapROIRequest(lX: 3).value(ofField: "l_x")?.number, 3)
        XCTAssertEqual(GetPointMapROIRequest.fields.map(\.name), ["x", "y", "z", "r", "l_x", "l_y", "l_z"])
        XCTAssertEqual(GetMapROIResponse.fields.map(\.name), ["sub_map"])
        XCTAssertEqual(ProjectedMapsInfoRequest.fields.map(\.name), ["projected_maps_info"])
        XCTAssertTrue(GetPointMapRequest.fields.isEmpty)
        XCTAssertEqual(GetPointMapRequest.rosTypeName, "map_msgs/srv/GetPointMap_Request")
    }
}
