#include "flightgear_process_node.hpp"

#include <tf2/LinearMath/Quaternion.hpp>
#include <numbers>

namespace {

Camera declareCamera(rclcpp::Node & node)
{
    return Camera({
        .width = static_cast<int>(node.declare_parameter("camera.width", 1280)),
        .height = static_cast<int>(node.declare_parameter("camera.height", 720)),
        .fps = static_cast<int>(node.declare_parameter("camera.fps", 30)),
        .roll = node.declare_parameter("camera.roll", 0.0),
        .pitch = node.declare_parameter("camera.pitch", 0.0),
        .yaw = node.declare_parameter("camera.yaw", 0.0),
        .fov = node.declare_parameter("camera.fov", 75.0),
        .cx = node.declare_parameter("camera.cx", 0.0),
        .cy = node.declare_parameter("camera.cy", 0.0),
        .distortion = {
            node.declare_parameter("camera.distortion.k1", 0.0),
            node.declare_parameter("camera.distortion.k2", 0.0),
            node.declare_parameter("camera.distortion.p1", 0.0),
            node.declare_parameter("camera.distortion.p2", 0.0),
            node.declare_parameter("camera.distortion.k3", 0.0)
        }
    });
}

ifc_msgs::msg::CameraInfo makeCameraInfo(const Camera & camera)
{
    constexpr double deg_to_rad = std::numbers::pi / 180.0;
    const double half_width = camera.getWidth() / 2.0;
    const double half_height = camera.getHeight() / 2.0;
    const double f = camera.getFocalLength();
    const cv::Point2d pp = camera.getPrincipalPoint();

    tf2::Quaternion q;
    q.setRPY(
        camera.getRoll() * deg_to_rad,
        camera.getPitch() * deg_to_rad,
        camera.getYaw() * deg_to_rad);

    ifc_msgs::msg::CameraInfo info;
    info.header.frame_id = "camera";
    info.status.value = ifc_msgs::msg::Status::VALID;
    info.stage = ifc_msgs::msg::CameraInfo::STAGE_GROUNDTRUTH;
    info.rotation = {
        static_cast<float>(q.x()), static_cast<float>(q.y()),
        static_cast<float>(q.z()), static_cast<float>(q.w())};
    info.focal_length = {
        static_cast<float>(f / half_width), static_cast<float>(f / half_height)};
    info.principal_point = {
        static_cast<float>((pp.x - (camera.getWidth() - 1) / 2.0) / half_width),
        static_cast<float>((pp.y - (camera.getHeight() - 1) / 2.0) / half_height)};
    info.distortion = static_cast<float>(camera.getDivisionDistortion());

    info.rotation_sd = {0.0f, 0.0f, 0.0f};
    info.focal_length_sd = {0.0f, 0.0f};
    info.principal_point_sd = {0.0f, 0.0f};
    info.distortion_sd = 0.0f;

    return info;
}

}  // namespace

FlightgearProcessNode::FlightgearProcessNode()
    : Node("flightgear_process_node"),
      _camera(declareCamera(*this)),
      _port_control(static_cast<int>(declare_parameter("fg.port.control", 5500))),
      _port_video(static_cast<int>(declare_parameter("gst.multicast_port", 5501))),
      _multicast_group(declare_parameter("gst.multicast_group", "239.255.0.1")),
      _multicast_iface(declare_parameter("gst.multicast_iface", "lo")),
      _metar(declare_parameter("fg.metar", "")),
      _startup_delay(rclcpp::Duration::from_seconds(declare_parameter("fg.control.startup_delay", 10.0)))
{
    _camera_info_pub = create_publisher<ifc_msgs::msg::CameraInfo>(
        declare_parameter("fg.groundtruth.camera_info_topic", "/flightgear/groundtruth/camera_info"),
        rclcpp::QoS(1).reliable().transient_local());

    publishCameraInfo();
}

void FlightgearProcessNode::publishCameraInfo()
{
    auto info = makeCameraInfo(_camera);
    info.header.stamp = now();
    _camera_info_pub->publish(info);
}

FlightgearProcessNode::~FlightgearProcessNode()
{
    _process.stop();
}

void FlightgearProcessNode::run()
{
    const Process::Environment env = {
        {"FGFS_WIDTH", std::to_string(_camera.getRenderSize().width)},
        {"FGFS_HEIGHT", std::to_string(_camera.getRenderSize().height)},
        {"FGFS_FOV", std::to_string(_camera.getRenderFov())},
        {"FGFS_FPS", std::to_string(_camera.getFps())},
        {"FGFS_PORT_CONTROL", std::to_string(_port_control)},
        {"FGFS_PORT_VIDEO", std::to_string(_port_video)},
        {"FGFS_MULTICAST_GROUP", _multicast_group},
        {"FGFS_MULTICAST_IFACE", _multicast_iface},
        {"FGFS_METAR", _metar}
    };

    if (!_process.run({SCRIPTS_DIR "/fgfs.sh"}, env)) {
        RCLCPP_ERROR(get_logger(), "Failed to start FlightGear");
        return;
    }

    get_clock()->sleep_for(_startup_delay);
}
