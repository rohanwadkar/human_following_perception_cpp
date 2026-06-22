/**
 * tracker_node.cpp
 * ================
 * Node 2 of 3 — Multi-person IoU tracker + target selection.
 *
 * WHAT IT DOES:
 *   • Receives JSON detection arrays from perception_node.
 *   • Associates each new detection with the existing track that has the
 *     highest IoU (Intersection-over-Union) with it.
 *   • Unmatched detections spawn new tracks with a fresh ID.
 *   • Tracks with no match for MAX_MISS consecutive frames are deleted.
 *   • Velocity (vx, vy) is estimated via an Exponential Moving Average
 *     (EMA) applied to the frame-to-frame displacement of each track centre.
 *   • The "target" is selected as the track closest to the horizontal
 *     frame centre (with a bonus for track age to prefer stable tracks).
 *
 * TOPICS SUBSCRIBED:
 *   /perception/detections  → std_msgs/String (JSON)
 *
 * TOPICS PUBLISHED:
 *   /tracker/tracks         → std_msgs/String (JSON — all active tracks)
 *   /tracker/target         → std_msgs/String (JSON — selected target only)
 *
 * ALGORITHM DETAIL — IoU matching:
 *   IoU = area(intersection) / area(union)
 *   Range: 0 (no overlap) → 1 (perfect overlap).
 *   We greedily match each detection to the highest-IoU track above
 *   IOU_THRESHOLD.  This is the same core idea as the SORT paper (2016).
 */

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <vector>
#include <sstream>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

#include "human_following_perception/perception_types.hpp"

using namespace std::chrono_literals;

// ── internal track state (richer than the public hfp::Track struct) ──────────
struct InternalTrack
{
  static int next_id;

  int   id;
  std::array<int,4> bbox;
  int   cx, cy;
  float distance_m;
  float conf;
  float vx = 0.0f, vy = 0.0f;
  int   age  = 1;
  int   miss = 0;

  // previous centre for velocity calc
  int   prev_cx, prev_cy;
  std::chrono::steady_clock::time_point last_time;

  explicit InternalTrack(const hfp::Detection& d)
  : id(next_id++), bbox(d.bbox), cx(d.cx), cy(d.cy),
    distance_m(d.distance_m), conf(d.conf),
    prev_cx(d.cx), prev_cy(d.cy),
    last_time(std::chrono::steady_clock::now())
  {}

  void update(const hfp::Detection& d)
  {
    auto now = std::chrono::steady_clock::now();
    float dt = std::chrono::duration<float>(now - last_time).count();
    dt = std::max(dt, 1e-3f);

    // EMA velocity (alpha = 0.4)
    constexpr float alpha = 0.4f;
    float raw_vx = static_cast<float>(d.cx - prev_cx) / dt;
    float raw_vy = static_cast<float>(d.cy - prev_cy) / dt;
    vx = alpha * raw_vx + (1.0f - alpha) * vx;
    vy = alpha * raw_vy + (1.0f - alpha) * vy;

    prev_cx    = cx;
    prev_cy    = cy;
    last_time  = now;

    bbox       = d.bbox;
    cx         = d.cx;
    cy         = d.cy;
    distance_m = d.distance_m;
    conf       = d.conf;
    miss       = 0;
    ++age;
  }

  /// Convert to the public Track struct (used for JSON serialisation)
  hfp::Track to_track() const
  {
    float speed = std::sqrt(vx*vx + vy*vy);

    std::string motion;
    if (std::abs(vx) < 5.0f)      motion = "Stationary";
    else if (vx > 0.0f)            motion = "Moving Right";
    else                            motion = "Moving Left";

    std::string position;
    if      (cx < hfp::FRAME_WIDTH / 3)       position = "Left";
    else if (cx < 2 * hfp::FRAME_WIDTH / 3)   position = "Centre";
    else                                        position = "Right";

    return hfp::Track{
      id, bbox, cx, cy,
      std::round(distance_m * 100.0f) / 100.0f,
      std::round(conf * 1000.0f) / 1000.0f,
      std::round(vx * 100.0f) / 100.0f,
      std::round(vy * 100.0f) / 100.0f,
      std::round(speed * 100.0f) / 100.0f,
      age, miss,
      position, motion
    };
  }
};

int InternalTrack::next_id = 1;

// ── IoU helper ────────────────────────────────────────────────────────────────
static float iou(const std::array<int,4>& a, const std::array<int,4>& b)
{
  int ix1 = std::max(a[0], b[0]);
  int iy1 = std::max(a[1], b[1]);
  int ix2 = std::min(a[2], b[2]);
  int iy2 = std::min(a[3], b[3]);

  int inter_w = std::max(0, ix2 - ix1);
  int inter_h = std::max(0, iy2 - iy1);
  float inter = static_cast<float>(inter_w * inter_h);

  if (inter == 0.0f) return 0.0f;

  float area_a = static_cast<float>((a[2]-a[0]) * (a[3]-a[1]));
  float area_b = static_cast<float>((b[2]-b[0]) * (b[3]-b[1]));
  return inter / (area_a + area_b - inter);
}


class TrackerNode : public rclcpp::Node
{
public:
  TrackerNode() : Node("tracker_node")
  {
    sub_ = create_subscription<std_msgs::msg::String>(
      "/perception/detections", 10,
      std::bind(&TrackerNode::on_detections, this, std::placeholders::_1));

    tracks_pub_ = create_publisher<std_msgs::msg::String>("/tracker/tracks",  10);
    target_pub_ = create_publisher<std_msgs::msg::String>("/tracker/target",  10);

    RCLCPP_INFO(get_logger(), "TrackerNode started.");
  }

private:
  // ── main callback ─────────────────────────────────────────────────────────
  void on_detections(const std_msgs::msg::String::SharedPtr msg)
  {
    auto detections = hfp::parse_detections(msg->data);
    associate_and_update(detections);
    publish_tracks();
    publish_target();
  }

  // ── IoU association ───────────────────────────────────────────────────────
  void associate_and_update(const std::vector<hfp::Detection>& detections)
  {
    std::vector<bool> det_matched(detections.size(), false);
    std::vector<bool> trk_matched(tracks_.size(),    false);

    // For each detection, find the best matching track
    for (size_t di = 0; di < detections.size(); ++di) {
      float best_iou  = hfp::IOU_THRESHOLD;
      int   best_tidx = -1;

      for (size_t ti = 0; ti < tracks_.size(); ++ti) {
        if (trk_matched[ti]) continue;
        float score = iou(detections[di].bbox, tracks_[ti].bbox);
        if (score > best_iou) {
          best_iou  = score;
          best_tidx = static_cast<int>(ti);
        }
      }

      if (best_tidx >= 0) {
        tracks_[best_tidx].update(detections[di]);
        trk_matched[best_tidx] = true;
        det_matched[di]        = true;
      }
    }

    // Unmatched detections → new tracks
    for (size_t di = 0; di < detections.size(); ++di) {
      if (!det_matched[di]) {
        tracks_.emplace_back(detections[di]);
      }
    }

    // Increment miss counter for unmatched tracks; prune dead ones
    for (size_t ti = 0; ti < tracks_.size(); ++ti) {
      if (!trk_matched[ti]) ++tracks_[ti].miss;
    }
    tracks_.erase(
      std::remove_if(tracks_.begin(), tracks_.end(),
                     [](const InternalTrack& t){ return t.miss > hfp::MAX_MISS; }),
      tracks_.end());
  }

  // ── publish all tracks ────────────────────────────────────────────────────
  void publish_tracks()
  {
    std::vector<hfp::Track> pub_tracks;
    pub_tracks.reserve(tracks_.size());
    for (const auto& t : tracks_) pub_tracks.push_back(t.to_track());

    std_msgs::msg::String msg;
    msg.data = hfp::to_json(pub_tracks);
    tracks_pub_->publish(msg);
  }

  // ── target selection & publish ────────────────────────────────────────────
  void publish_target()
  {
    std_msgs::msg::String msg;

    if (tracks_.empty()) {
      msg.data = "{\"target\":null}";
      target_pub_->publish(msg);
      return;
    }

    /**
     * Target Selection Strategy:
     *   score(t) = |cx - frame_centre_x|  -  min(age, 30) * 2
     *
     *   Lower score = better target.
     *   The age bonus prevents the robot from "jumping" to a newly-detected
     *   person when the current stable target briefly wanders off-centre.
     */
    const int centre_x = hfp::FRAME_WIDTH / 2;
    auto best = std::min_element(tracks_.begin(), tracks_.end(),
      [centre_x](const InternalTrack& a, const InternalTrack& b) {
        float sa = std::abs(a.cx - centre_x) - std::min(a.age, 30) * 2.0f;
        float sb = std::abs(b.cx - centre_x) - std::min(b.age, 30) * 2.0f;
        return sa < sb;
      });

    std::string target_json = "{\"target\":" + hfp::to_json(best->to_track()) + "}";
    msg.data = target_json;
    target_pub_->publish(msg);
  }

  // ── members ───────────────────────────────────────────────────────────────
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr    tracks_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr    target_pub_;
  std::vector<InternalTrack>                             tracks_;
};


int main(int argc, char* argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<TrackerNode>());
  rclcpp::shutdown();
  return 0;
}
