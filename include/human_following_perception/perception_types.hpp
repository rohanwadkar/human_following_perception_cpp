#pragma once
/**
 * perception_types.hpp
 * ====================
 * Shared data structures and constants used by all three nodes.
 *
 * In a production package these would be custom ROS2 .msg/.srv files.
 * Here we use plain C++ structs serialised to JSON strings so the package
 * stays self-contained (no extra message generation step required).
 */

#include <string>
#include <vector>
#include <array>
#include <sstream>
#include <cmath>

namespace hfp   // human_following_perception
{

// ── Detection (output of perception_node) ────────────────────────────────────
struct Detection
{
  std::array<int, 4> bbox;   // [x1, y1, x2, y2] pixels
  float conf;
  int   cx;                  // centre x (pixels)
  int   cy;                  // centre y (pixels)
  float distance_m;          // approximate depth via pinhole model
};

// ── Track (output of tracker_node) ───────────────────────────────────────────
struct Track
{
  int   id;
  std::array<int, 4> bbox;
  int   cx;
  int   cy;
  float distance_m;
  float conf;
  float vx;                  // velocity x (pixels/frame, EMA smoothed)
  float vy;
  float speed;
  int   age;                 // total frames alive
  int   miss;                // consecutive missed frames
  std::string position;      // "Left" | "Centre" | "Right"
  std::string motion;        // "Stationary" | "Moving Left" | "Moving Right"
};

// ── Camera / depth constants ──────────────────────────────────────────────────
constexpr float FOCAL_LENGTH_PX  = 600.0f;   // for a 640-wide frame
constexpr float REAL_PERSON_H_M  = 1.75f;    // assumed human height (metres)
constexpr int   FRAME_WIDTH      = 640;
constexpr int   FRAME_HEIGHT     = 480;
constexpr float CONF_THRESHOLD   = 0.45f;
constexpr float IOU_THRESHOLD    = 0.25f;
constexpr int   MAX_MISS         = 10;

// ── Tiny JSON helpers ─────────────────────────────────────────────────────────
// We hand-roll minimal JSON serialisation to avoid a heavy dependency.
// The format is always a flat JSON object or array of objects.

inline std::string escape(const std::string& s)
{
  // minimal escaping for string values
  std::string out;
  for (char c : s) {
    if (c == '"')  out += "\\\"";
    else           out += c;
  }
  return out;
}

/// Serialise a Detection to a JSON object string
inline std::string to_json(const Detection& d)
{
  std::ostringstream o;
  o << "{"
    << "\"bbox\":[" << d.bbox[0] << "," << d.bbox[1] << ","
                    << d.bbox[2] << "," << d.bbox[3] << "],"
    << "\"conf\":"       << d.conf       << ","
    << "\"cx\":"         << d.cx         << ","
    << "\"cy\":"         << d.cy         << ","
    << "\"distance_m\":" << d.distance_m
    << "}";
  return o.str();
}

/// Serialise a vector of Detections to a JSON array string
inline std::string to_json(const std::vector<Detection>& dets)
{
  std::string out = "[";
  for (size_t i = 0; i < dets.size(); ++i) {
    out += to_json(dets[i]);
    if (i + 1 < dets.size()) out += ",";
  }
  out += "]";
  return out;
}

/// Serialise a Track to a JSON object string
inline std::string to_json(const Track& t)
{
  std::ostringstream o;
  o << "{"
    << "\"id\":"         << t.id         << ","
    << "\"bbox\":[" << t.bbox[0] << "," << t.bbox[1] << ","
                    << t.bbox[2] << "," << t.bbox[3] << "],"
    << "\"cx\":"         << t.cx         << ","
    << "\"cy\":"         << t.cy         << ","
    << "\"distance_m\":" << t.distance_m << ","
    << "\"conf\":"       << t.conf       << ","
    << "\"vx\":"         << t.vx         << ","
    << "\"vy\":"         << t.vy         << ","
    << "\"speed\":"      << t.speed      << ","
    << "\"age\":"        << t.age        << ","
    << "\"miss\":"       << t.miss       << ","
    << "\"position\":\"" << escape(t.position) << "\","
    << "\"motion\":\""   << escape(t.motion)   << "\""
    << "}";
  return o.str();
}

/// Serialise a vector of Tracks to a JSON array string
inline std::string to_json(const std::vector<Track>& tracks)
{
  std::string out = "[";
  for (size_t i = 0; i < tracks.size(); ++i) {
    out += to_json(tracks[i]);
    if (i + 1 < tracks.size()) out += ",";
  }
  out += "]";
  return out;
}

// ── Tiny JSON parser (Detection only, hand-rolled) ───────────────────────────
// Parses the specific format produced by to_json(Detection).
// A real system would use nlohmann/json or RapidJSON.

/// Extract integer value after a key like "cx": in a JSON object string
inline int parse_int(const std::string& json, const std::string& key)
{
  auto pos = json.find("\"" + key + "\":");
  if (pos == std::string::npos) return 0;
  pos += key.size() + 3;
  return std::stoi(json.substr(pos));
}

/// Extract float value after a key
inline float parse_float(const std::string& json, const std::string& key)
{
  auto pos = json.find("\"" + key + "\":");
  if (pos == std::string::npos) return 0.0f;
  pos += key.size() + 3;
  return std::stof(json.substr(pos));
}

/// Extract string value after a key (e.g. "position":"Left")
inline std::string parse_str(const std::string& json, const std::string& key)
{
  auto pos = json.find("\"" + key + "\":\"");
  if (pos == std::string::npos) return "";
  pos += key.size() + 4;
  auto end = json.find('"', pos);
  return json.substr(pos, end - pos);
}

/// Parse [x1,y1,x2,y2] bbox array from a JSON object string
inline std::array<int,4> parse_bbox(const std::string& json)
{
  auto pos = json.find("\"bbox\":[");
  if (pos == std::string::npos) return {0,0,0,0};
  pos += 8;
  std::array<int,4> b{};
  for (int i = 0; i < 4; ++i) {
    auto comma = json.find_first_of(",]", pos);
    b[i] = std::stoi(json.substr(pos, comma - pos));
    pos   = comma + 1;
  }
  return b;
}

/// Parse one Detection object from its JSON string representation
inline Detection parse_detection(const std::string& obj)
{
  Detection d;
  d.bbox       = parse_bbox(obj);
  d.conf       = parse_float(obj, "conf");
  d.cx         = parse_int  (obj, "cx");
  d.cy         = parse_int  (obj, "cy");
  d.distance_m = parse_float(obj, "distance_m");
  return d;
}

/// Parse a JSON array of Detection objects
inline std::vector<Detection> parse_detections(const std::string& json)
{
  std::vector<Detection> result;
  size_t pos = 0;
  while (true) {
    auto start = json.find('{', pos);
    if (start == std::string::npos) break;
    // find matching closing brace
    int depth = 0;
    size_t end = start;
    for (; end < json.size(); ++end) {
      if (json[end] == '{') ++depth;
      else if (json[end] == '}') { --depth; if (depth == 0) break; }
    }
    result.push_back(parse_detection(json.substr(start, end - start + 1)));
    pos = end + 1;
  }
  return result;
}

/// Parse one Track from its JSON string
inline Track parse_track(const std::string& obj)
{
  Track t;
  t.id         = parse_int  (obj, "id");
  t.bbox       = parse_bbox (obj);
  t.cx         = parse_int  (obj, "cx");
  t.cy         = parse_int  (obj, "cy");
  t.distance_m = parse_float(obj, "distance_m");
  t.conf       = parse_float(obj, "conf");
  t.vx         = parse_float(obj, "vx");
  t.vy         = parse_float(obj, "vy");
  t.speed      = parse_float(obj, "speed");
  t.age        = parse_int  (obj, "age");
  t.position   = parse_str  (obj, "position");
  t.motion     = parse_str  (obj, "motion");
  return t;
}

/// Parse a JSON array of Track objects
inline std::vector<Track> parse_tracks(const std::string& json)
{
  std::vector<Track> result;
  size_t pos = 0;
  while (true) {
    auto start = json.find('{', pos);
    if (start == std::string::npos) break;
    int depth = 0;
    size_t end = start;
    for (; end < json.size(); ++end) {
      if (json[end] == '{') ++depth;
      else if (json[end] == '}') { --depth; if (depth == 0) break; }
    }
    result.push_back(parse_track(json.substr(start, end - start + 1)));
    pos = end + 1;
  }
  return result;
}

}  // namespace hfp
