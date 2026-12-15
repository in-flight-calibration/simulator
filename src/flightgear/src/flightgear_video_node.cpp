#include "flightgear_video_node.hpp"

#include <cv_bridge/cv_bridge.hpp>
#include <image_transport/image_transport.hpp>
#include <image_transport/version.h>

#include <chrono>
#include <utility>

FlightgearVideoNode::FlightgearVideoNode(const Camera& camera)
    : Node("flightgear_video_node"),
      _camera(camera),
      _udp_port(static_cast<std::uint16_t>(declare_parameter("gst.multicast_port", 5501))),
      _topic(declare_parameter("fg.image.fg_image_topic", "/flightgear/image")),
      _multicast_group(declare_parameter("gst.multicast_group", "239.255.0.1")),
      _multicast_iface(declare_parameter("gst.multicast_iface", "lo")),
      _update_interval(rclcpp::Duration::from_seconds(0.001)),
      _stats_interval(rclcpp::Duration::from_seconds(
          declare_parameter("fg.image.stats_interval", 5.0)))
{

#if IMAGE_TRANSPORT_VERSION_MAJOR > 6 || (IMAGE_TRANSPORT_VERSION_MAJOR == 6 && IMAGE_TRANSPORT_VERSION_MINOR >= 4)
    _image_pub = image_transport::create_publisher(
        *this,_topic, rclcpp::SensorDataQoS()
    );
#else
    _image_pub = image_transport::create_publisher(
        this,_topic, rclcpp::SensorDataQoS().get_rmw_qos_profile()
    );
#endif

    _delay_sub = create_subscription<ifc_msgs::msg::Delay>(
        declare_parameter("fg.groundtruth.delay_topic", "/flightgear/groundtruth/delay"),
        rclcpp::QoS(1).reliable().transient_local(),
        [this](const ifc_msgs::msg::Delay::SharedPtr msg) {
            _delay_ns = static_cast<std::int64_t>(-msg->delay);
        });
}

FlightgearVideoNode::~FlightgearVideoNode()
{
    _running = false;

    if (_cap.isOpened()) {
        _cap.release();
    }

    if (_capture_thread.joinable()) {
        _capture_thread.join();
    }
}

void FlightgearVideoNode::run()
{
    if (!openPipeline()) {
        RCLCPP_ERROR(
            get_logger(),
            "Failed to open GStreamer UDP stream on port %u",
            static_cast<unsigned>(_udp_port));
        return;
    }

    _frames_received.store(0, std::memory_order_relaxed);
    const double stats_seconds = _stats_interval.seconds();
    _stats_timer = rclcpp::create_timer(
        this,
        get_clock(),
        _stats_interval,
        [this, stats_seconds]() {
            const auto captured = _frames_received.exchange(
                0, std::memory_order_relaxed) / stats_seconds;
            const auto sent = _frames_sent.exchange(
                0, std::memory_order_relaxed) / stats_seconds;

            RCLCPP_INFO(
                get_logger(),
                "Capture: %.2f, Sent: %.2f FPS",
                captured,
                sent);
    });

    _running = true;
    _capture_thread = std::thread(
        &FlightgearVideoNode::captureLoop,
        this);

    _timer = rclcpp::create_timer(
        this,
        get_clock(),
        _update_interval,
        std::bind(&FlightgearVideoNode::update, this));

    RCLCPP_INFO(
        get_logger(),
        "Video Node started: UDP port=%u, topic=%s",
        static_cast<unsigned>(_udp_port),
        _topic.c_str());
}

bool FlightgearVideoNode::openPipeline()
{
    const auto pipeline_string = std::format(
        "udpsrc multicast-group={} "
        "auto-multicast=true "
        "multicast-iface={} "
        "port={} "
        "! application/x-rtp,"
        "media=video,"
        "encoding-name=H264,"
        "payload=96 "
        "! rtph264depay "
        "! h264parse "
        "! avdec_h264 "
        "! videoconvert "
        "! appsink "
        "sync=false "
        "drop=true "
        "max-buffers=1",
        _multicast_group,
        _multicast_iface,
        _udp_port);

    RCLCPP_INFO(
        get_logger(),
        "Opening GStreamer pipeline: %s",
        pipeline_string.c_str());

    return _cap.open(
        pipeline_string,
        cv::CAP_GSTREAMER);
}

void FlightgearVideoNode::captureLoop()
{
    while (_running && rclcpp::ok()) {
        cv::Mat frame;

        if (!_cap.read(frame) || frame.empty()) {
            continue;
        }

        _frames_received.fetch_add(1, std::memory_order_relaxed);

        {
            std::lock_guard<std::mutex> lock(_frame_mutex);
            _frames.emplace_back(now(), std::move(frame));
        }
    }
}

void FlightgearVideoNode::update()
{
    const rclcpp::Duration delay(std::chrono::nanoseconds(_delay_ns.load()));
    const rclcpp::Time due = now() - delay;
    std::optional<std::pair<rclcpp::Time, cv::Mat>> due_frame;

    {
        std::lock_guard<std::mutex> lock(_frame_mutex);

        while (!_frames.empty() && _frames.front().first <= due) {
            due_frame = std::move(_frames.front());
            _frames.pop_front();
        }
    }

    if (!due_frame) {
        return;
    }

    auto & [captured, frame] = *due_frame;
    const rclcpp::Time stamp = captured + delay;

    if (_last_stamp && stamp <= *_last_stamp) {
        return;
    }

    if (frame.size() != _camera.getRenderSize()) {
        cv::resize(frame, frame, _camera.getRenderSize());
    }

    cv::Mat output;
    cv::remap(frame, output, _camera.getPixelMap(), cv::noArray(), cv::INTER_LINEAR);

    auto msg = cv_bridge::CvImage(
        std_msgs::msg::Header{},
        "bgr8",
        output).toImageMsg();
    msg->header.stamp = stamp;
    _image_pub.publish(msg);
    
    _last_stamp = stamp;
    _frames_sent.fetch_add(1, std::memory_order_relaxed);
}
