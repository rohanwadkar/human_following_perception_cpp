/**
 * publisher_node.cpp
 * ==================
 * Node 3 of 3 — ROS2 topic publisher + RViz2 visualisation.
 *
 * WHAT IT DOES:
 *   • Subscribes to /tracker/tracks  and  /tracker/target  (JSON strings)
 *   • Converts them to proper ROS2 message types
 *   • Publishes the human-readable summary string your spec requires:
 *       "Target ID: 1 | Position: Left | Distance: ~2.3m | Velocity: Moving Right"
 *   • Publishes geometry_msgs/Point   (3D position in camera frame)
 *   • Publishes geometry_msgs/Vector3 (velocity vector)
 *   • Publishes visualization_msgs/MarkerArray  (green cubes — all tracks)
 *   • Publishes visualization_msgs/Marker       (red cube  — selected target)
 *   • Publishes visualization_msgs/Marker       (text HUD  — label over target)
 *
 * RViz COORDINATE SYSTEM:
 *   We treat the scene as a top-down 2D plane:
 *     X  = horizontal (right is positive), mapped from pixel cx
 *     Y  = depth (distance from camera),   mapped from distance_m
 *     Z  = 0 (no height info from monocular camera)
 *   This gives intuitive RViz top-down view without a depth sensor.
 *
 * PIXEL → METRES (X axis):
 *   normalised = (cx - frame_width/2) / (frame_width/2)    range [-1, 1]
 *   x_metres   = normalised * FOV_METRES_AT_1M              ≈ ±1.2 m at 1 m
 */

#include <cmath>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/vector3.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

#include "human_following_perception/perception_types.hpp"

using Marker      = visualization_msgs::msg::Marker;
using MarkerArray = visualization_msgs::msg::MarkerArray;
using Color       = std_msgs::msg::ColorRGBA;

// ── colour helpers ────────────────────────────────────────────────────────────
static Color make_color(float r, float g, float b, float a)
{
  Color c; c.r = r; c.g = g; c.b = b; c.a = a; return c;
}
static const Color GREEN  = make_color(0.0f, 1.0f, 0.2f, 0.8f);
static const Color RED    = make_color(1.0f, 0.1f, 0.1f, 0.9f);
static const Color CYAN   = make_color(0.0f, 1.0f, 1.0f, 0.8f);
static const Color WHITE  = make_color(1.0f, 1.0f, 1.0f, 1.0f);

// Marker lifetime: 200 ms — RViz auto-clears stale markers
static builtin_interfaces::msg::Duration make_lifetime()
{
  builtin_interfaces::msg::Duration d;
  d.sec     = 0;
  d.nanosec = 200'000'000;
  return d;
}

// ── coordinate conversion ─────────────────────────────────────────────────────
static float px_to_metres_x(int cx_px,
                              int   frame_width      = hfp::FRAME_WIDTH,
                              float fov_metres_at_1m = 1.2f)
{
  float normalised = (cx_px - frame_width / 2.0f) / (frame_width / 2.0f);
  return normalised * fov_metres_at_1m;
}


class PublisherNode : public rclcpp::Node
{
public:
  PublisherNode() : Node("publisher_node"), has_target_(false)
  {
    // ── subscribers ─────────────────────────────────────────────────────────
    tracks_sub_ = create_subscription<std_msgs::msg::String>(
      "/tracker/tracks", 10,
      std::bind(&PublisherNode::on_tracks, this, std::placeholders::_1));

    target_sub_ = create_subscription<std_msgs::msg::String>(
      "/tracker/target", 10,
      std::bind(&PublisherNode::on_target, this, std::placeholders::_1));

    // ── publishers ───────────────────────────────────────────────────────────
    info_pub_    = create_publisher<std_msgs::msg::String>     ("/output/target_info",     10);
    pose_pub_    = create_publisher<geometry_msgs::msg::Point>  ("/output/target_pose",     10);
    vel_pub_     = create_publisher<geometry_msgs::msg::Vector3>("/output/target_velocity", 10);
    markers_pub_ = create_publisher<MarkerArray>                ("/output/all_markers",     10);
    tgt_pub_     = create_publisher<Marker>                     ("/output/target_marker",   10);
    txt_pub_     = create_publisher<Marker>                     ("/output/text_marker",     10);

    RCLCPP_INFO(get_logger(), "PublisherNode started.");
  }

private:
  // ── callbacks ─────────────────────────────────────────────────────────────
  void on_tracks(const std_msgs::msg::String::SharedPtr msg)
  {
    latest_tracks_ = hfp::parse_tracks(msg->data);
    publish_all_markers();
  }

  void on_target(const std_msgs::msg::String::SharedPtr msg)
  {
    // msg->data is either {"target":null} or {"target":{...track json...}}
    const std::string& data = msg->data;
    has_target_ = (data.find("\"target\":null") == std::string::npos);

    if (!has_target_) return;

    // Extract the inner track JSON object
    auto start = data.find('{', data.find("\"target\":") + 9);
    if (start == std::string::npos) { has_target_ = false; return; }
    // find the outermost closing brace of the track object
    int depth = 0; size_t end = start;
    for (; end < data.size(); ++end) {
      if (data[end] == '{') ++depth;
      else if (data[end] == '}') { --depth; if (depth == 0) break; }
    }
    latest_target_ = hfp::parse_track(data.substr(start, end - start + 1));
    publish_target_msgs();
  }

  // ── target publishers ─────────────────────────────────────────────────────
  void publish_target_msgs()
  {
    const auto& t = latest_target_;

    // 1. Human-readable summary (the spec output)
    std::ostringstream summary;
    summary << "Target ID: "  << t.id
            << " | Position: " << t.position
            << " | Distance: ~" << t.distance_m << "m"
            << " | Velocity: "  << t.motion;

    std_msgs::msg::String info;
    info.data = summary.str();
    info_pub_->publish(info);
    RCLCPP_INFO(get_logger(), "%s", summary.str().c_str());

    // 2. 3D position (geometry_msgs/Point)
    geometry_msgs::msg::Point pose;
    pose.x = static_cast<double>(px_to_metres_x(t.cx));
    pose.y = static_cast<double>(t.distance_m);
    pose.z = 0.0;
    pose_pub_->publish(pose);

    // 3. Velocity vector (geometry_msgs/Vector3)
    geometry_msgs::msg::Vector3 vel;
    vel.x = static_cast<double>(t.vx) * 0.01;  // rough pixel/frame → m/s scale
    vel.y = 0.0;
    vel.z = 0.0;
    vel_pub_->publish(vel);

    // 4. Target box marker (RED)
    tgt_pub_->publish(make_box_marker(t, 0, RED, "target", 1.2f));

    // 5. HUD text marker
    txt_pub_->publish(make_text_marker(t));
  }

  // ── all-tracks MarkerArray ────────────────────────────────────────────────
  void publish_all_markers()
  {
    MarkerArray arr;
    for (size_t i = 0; i < latest_tracks_.size(); ++i) {
      bool is_target = has_target_ &&
                       (latest_tracks_[i].id == latest_target_.id);
      arr.markers.push_back(
        make_box_marker(latest_tracks_[i],
                        static_cast<int>(i) + 10,
                        is_target ? CYAN : GREEN,
                        "all_tracks"));
    }
    markers_pub_->publish(arr);
  }

  // ── marker builders ───────────────────────────────────────────────────────
  Marker make_box_marker(const hfp::Track& t, int marker_id,
                          const Color& color,
                          const std::string& ns,
                          float scale = 1.0f) const
  {
    Marker m;
    m.header.frame_id    = "camera_frame";
    m.header.stamp       = get_clock()->now();
    m.ns                 = ns;
    m.id                 = marker_id;
    m.type               = Marker::CUBE;
    m.action             = Marker::ADD;
    m.pose.position.x    = static_cast<double>(px_to_metres_x(t.cx));
    m.pose.position.y    = static_cast<double>(t.distance_m);
    m.pose.position.z    = 0.0;
    m.pose.orientation.w = 1.0;
    m.scale.x            = 0.5 * scale;
    m.scale.y            = 0.5 * scale;
    m.scale.z            = 1.8 * scale;   // approximate person height
    m.color              = color;
    m.lifetime           = make_lifetime();
    return m;
  }

  Marker make_text_marker(const hfp::Track& t) const
  {
    Marker m;
    m.header.frame_id    = "camera_frame";
    m.header.stamp       = get_clock()->now();
    m.ns                 = "labels";
    m.id                 = 999;
    m.type               = Marker::TEXT_VIEW_FACING;
    m.action             = Marker::ADD;
    m.pose.position.x    = static_cast<double>(px_to_metres_x(t.cx));
    m.pose.position.y    = static_cast<double>(t.distance_m);
    m.pose.position.z    = 1.2;
    m.pose.orientation.w = 1.0;
    m.scale.z            = 0.25;   // text height (metres)
    m.color              = WHITE;
    m.lifetime           = make_lifetime();

    std::ostringstream text;
    text << "ID:" << t.id << "\n"
         << t.position    << "\n"
         << t.distance_m  << "m\n"
         << t.motion;
    m.text = text.str();
    return m;
  }

  // ── members ───────────────────────────────────────────────────────────────
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr      tracks_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr      target_sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr         info_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Point>::SharedPtr     pose_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Vector3>::SharedPtr   vel_pub_;
  rclcpp::Publisher<MarkerArray>::SharedPtr                   markers_pub_;
  rclcpp::Publisher<Marker>::SharedPtr                        tgt_pub_;
  rclcpp::Publisher<Marker>::SharedPtr                        txt_pub_;

  std::vector<hfp::Track> latest_tracks_;
  hfp::Track               latest_target_;
  bool                     has_target_;
};


int main(int argc, char* argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PublisherNode>());
  rclcpp::shutdown();
  return 0;
}
