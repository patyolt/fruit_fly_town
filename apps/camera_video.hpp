// Cameras (free, fixed shot, path, follow a body, first person from a body) and video recording
// (every frame straight into ffmpeg, MP4) for any Polyscope window: the editor's replay of runs
// (replay_view.hpp) and the live labs (fft_fluid, fft_deform, fft_deform_fluid). Only drawing,
// no physics. See docs/USER_GUIDE.md, "Replay, cameras and videos".
#pragma once
#include "fft/model/Body.hpp"
#include <imgui.h>
#include <nlohmann/json.hpp>
#include <polyscope/polyscope.h>
#include <polyscope/screenshot.h>
#include <polyscope/surface_mesh.h>
#include <polyscope/view.h>
#include <algorithm>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <functional>
#include <string>
#include <vector>

namespace fft_view {
namespace fs = std::filesystem;
using fft::Vec3;
using nlohmann::json;

inline glm::vec3 toGlm(const Vec3& v) { return {float(v.x()), float(v.y()), float(v.z())}; }
inline Vec3 vec3(const json& a) { return Vec3(a[0].get<double>(), a[1].get<double>(), a[2].get<double>()); }
inline std::string shellQuote(const fs::path& p) { return "'" + p.string() + "'"; }

// Polyscope sizes the ground checkerboard, the clip planes and the zoom speed by the extents of
// all structures, recomputed whenever one changes, i.e. every frame for the water. One water
// particle that flies far away then makes the ground grow and the scene look like it shrinks.
// Call after drawing a scene's start state: the extents are taken from it once and then kept.
inline void fixSceneExtents() {
  polyscope::options::automaticallyComputeSceneExtents = true;
  polyscope::updateStructureExtents();
  polyscope::options::automaticallyComputeSceneExtents = false;
}

// ---------------------------------------------------------------- one camera placement
struct Shot {
  double time = 0;                   // s (path keyframes)
  glm::vec3 position{6, -8, 5}, target{0, 0, .5};
  float fov = 45;                    // vertical field of view, degrees (smaller = zoomed in)
};
inline json shotToJson(const Shot& s) {
  return {{"time", s.time},
          {"position", {s.position.x, s.position.y, s.position.z}},
          {"target", {s.target.x, s.target.y, s.target.z}},
          {"fov", s.fov}};
}
inline Shot shotFromJson(const json& j) {
  Shot s;
  s.time = j.value("time", 0.);
  auto v = [](const json& a) { return glm::vec3(a[0].get<float>(), a[1].get<float>(), a[2].get<float>()); };
  if (j.contains("position")) s.position = v(j["position"]);
  if (j.contains("target")) s.target = v(j["target"]);
  s.fov = j.value("fov", 45.f);
  return s;
}
// The view the user has now (mouse camera): position, a point it looks at, field of view.
inline Shot currentShot(double time) {
  Shot s;
  s.time = time;
  s.position = polyscope::view::getCameraWorldPosition();
  float distance = glm::length(polyscope::view::getViewCenter() - s.position);
  s.target = s.position + polyscope::view::getLookVec() * (distance > 1e-3f ? distance : 5.f);
  s.fov = polyscope::view::getVerticalFieldOfViewDegrees();
  return s;
}
inline void applyShot(glm::vec3 position, glm::vec3 target, float fov) {
  glm::vec3 look = target - position;
  if (!(glm::length(look) > 1e-6f)) return;
  if (std::abs(glm::normalize(look).z) > .999f) target.x += 1e-3f * glm::length(look);  // straight up/down
  polyscope::view::setVerticalFieldOfViewDegrees(fov);
  polyscope::view::lookAt(position, target, glm::vec3(0, 0, 1));
}

// Catmull-Rom spline through p1..p2 (p0, p3 the neighbours), u in [0, 1]: smooth paths.
inline glm::vec3 catmullRom(glm::vec3 p0, glm::vec3 p1, glm::vec3 p2, glm::vec3 p3, float u) {
  return .5f * (2.f * p1 + (p2 - p0) * u + (2.f * p0 - 5.f * p1 + 4.f * p2 - p3) * u * u +
                (3.f * p1 - p0 - 3.f * p2 + p3) * u * u * u);
}

// ---------------------------------------------------------------- the camera
struct CameraRig {
  enum Mode { Free, Fixed, Path, Follow, FirstPerson, Track };
  static constexpr const char* kModeNames[] = {"free", "fixed", "path", "follow", "first_person", "track"};
  int mode = Free;
  Shot fixed;
  std::vector<Shot> path;        // keyframes, sorted by time
  std::string body;              // followed / first-person body id
  glm::vec3 offset{-2.5f, -2.5f, 1.5f};  // follow: camera position minus the body's position
  float offsetRadius = 0;        // follow: > 0: `offset` is for a body of this radius, scales with it
  float followFov = 50, followSmoothing = .3f;  // s, how long the camera takes to catch up
  float firstPersonFov = 75, eyeHeight = 0, lookSmoothing = .3f;
  bool levelHorizon = true;      // first person: look horizontally (no bobbing with the hops)
  bool adjusting = false;        // fixed / path: leave the mouse camera free to set up shots

  // state between frames
  bool primed = false;
  glm::vec3 position{0}, target{0}, look{1, 0, 0};
  float scale = 1;               // follow: offset scale (body radius / offsetRadius)
  Shot used;                     // the last placement by apply() (when `placed`)
  bool placed = false;

  json toJson() const {
    json keys = json::array();
    for (const auto& k : path) keys.push_back(shotToJson(k));
    return {{"mode", kModeNames[mode]}, {"fixed", shotToJson(fixed)}, {"path", keys}, {"body", body},
            {"offset", {offset.x, offset.y, offset.z}}, {"offset_radius", offsetRadius}, {"follow_fov", followFov},
            {"follow_smoothing", followSmoothing}, {"first_person_fov", firstPersonFov},
            {"eye_height", eyeHeight}, {"look_smoothing", lookSmoothing}, {"level_horizon", levelHorizon}};
  }
  void fromJson(const json& j) {
    mode = Free;  // a name (kModeNames) or, in older camera files, the number
    if (j.contains("mode") && j["mode"].is_number()) mode = std::clamp(j["mode"].get<int>(), 0, int(Track));
    if (j.contains("mode") && j["mode"].is_string())
      for (int m = 0; m <= Track; ++m)
        if (j["mode"] == kModeNames[m]) mode = m;
    if (j.contains("fixed")) fixed = shotFromJson(j["fixed"]);
    path.clear();
    for (const auto& k : j.value("path", json::array())) path.push_back(shotFromJson(k));
    body = j.value("body", std::string());
    if (j.contains("offset")) offset = {j["offset"][0].get<float>(), j["offset"][1].get<float>(), j["offset"][2].get<float>()};
    offsetRadius = j.value("offset_radius", offsetRadius);
    followFov = j.value("follow_fov", followFov);
    followSmoothing = j.value("follow_smoothing", followSmoothing);
    firstPersonFov = j.value("first_person_fov", firstPersonFov);
    eyeHeight = j.value("eye_height", eyeHeight);
    lookSmoothing = j.value("look_smoothing", lookSmoothing);
    levelHorizon = j.value("level_horizon", levelHorizon);
    primed = false, scale = 1;
  }

  // A smooth spline through the keyframes (Hermite, tangents from the neighbours divided by
  // their time apart, so the speed does not jump at keyframes spaced unevenly in time); it starts
  // and stops at rest in the first and last keyframe (eases in and out).
  Shot pathShot(double t) const {
    if (path.size() == 1 || t <= path.front().time) return path.front();
    if (t >= path.back().time) return path.back();
    size_t i = 0;
    while (path[i + 1].time < t) ++i;
    const Shot &b = path[i], &c = path[i + 1];
    float h = float(c.time - b.time), u = float((t - b.time) / h);
    float h00 = (1 + 2 * u) * (1 - u) * (1 - u), h10 = u * (1 - u) * (1 - u), h01 = u * u * (3 - 2 * u), h11 = u * u * (u - 1);
    auto slope = [&](size_t k, auto get) {  // per second
      using T = decltype(get(path[k]));
      if (k == 0 || k + 1 == path.size()) return T(0);
      return (get(path[k + 1]) - get(path[k - 1])) / float(path[k + 1].time - path[k - 1].time);
    };
    auto spline = [&](auto get) { return h00 * get(b) + h10 * h * slope(i, get) + h01 * get(c) + h11 * h * slope(i + 1, get); };
    Shot s;
    s.time = t;
    s.position = spline([](const Shot& k) { return k.position; });
    s.target = spline([](const Shot& k) { return k.target; });
    s.fov = spline([](const Shot& k) { return k.fov; });
    return s;
  }

  // Place the camera at replay time t. dt: time since the previous placement (0 after a jump:
  // no smoothing). `b`: the chosen body (follow / first person / track) and its velocity.
  // `used` gets the placement (position, target, fov) when the rig placed the camera.
  void apply(double t, double dt, const fft::Body* b, const Vec3& velocity) {
    float nearClip = mode == FirstPerson ? .01f / std::max(polyscope::state::lengthScale, 1e-3f) : .005f;
    if (polyscope::view::nearClip != nearClip) polyscope::view::nearClip = nearClip;  // see small things close up
    placed = false;
    auto place = [&](glm::vec3 p, glm::vec3 q, float fov) {
      used = {t, p, q, fov}, placed = true;
      applyShot(p, q, fov);
    };
    if (mode == Free || (adjusting && (mode == Fixed || mode == Path || mode == Track))) return;
    if (mode == Fixed) return place(fixed.position, fixed.target, fixed.fov);
    if (mode == Path) {
      if (path.empty()) return;
      Shot s = pathShot(t);
      return place(s.position, s.target, s.fov);
    }
    if (!b) return;
    glm::vec3 p = toGlm(b->position);
    auto blend = [&](float tau) { return primed && dt > 0 ? float(1 - std::exp(-dt / std::max(tau, 1e-3f))) : 1.f; };
    if (mode == Track) {  // standing camera (fixed or along the path), turning to keep the body in view
      target += (p - target) * blend(followSmoothing);
      primed = true;
      Shot s = path.empty() ? fixed : pathShot(t);
      return place(s.position, target, s.fov);
    }
    if (mode == Follow) {
      // offset_radius > 0: the offset was set for a body of that radius and grows and shrinks
      // with the body's radius (a fly that grows tenfold is filmed from ten times as far).
      if (offsetRadius > 0 && b->radius > 0) scale = float(b->radius) / offsetRadius;
      float a = blend(followSmoothing);
      position += (p + offset * scale - position) * a;
      target += (p - target) * a;
      primed = true;
      return place(position, target, followFov);
    }
    // First person: from the body's surface, looking where it moves (smoothed).
    glm::vec3 v = toGlm(velocity);
    if (levelHorizon) v.z = 0;
    if (glm::length(v) > .05f) look = glm::normalize(look + (glm::normalize(v) - look) * blend(lookSmoothing));
    if (levelHorizon) look.z = 0;
    if (!(glm::length(look) > 1e-3f)) look = {1, 0, 0};
    look = glm::normalize(look);
    primed = true;
    glm::vec3 eye = p + look * float(b->radius + .02) + glm::vec3(0, 0, eyeHeight);
    place(eye, eye + look, firstPersonFov);
  }
};

// ---------------------------------------------------------------- video recording
struct Recorder {
  bool active = false;
  char name[64] = "video";
  int written = 0;
  fs::path video, frames;    // the MP4; the PNG folder (only without ffmpeg)
  FILE* ffmpeg = nullptr;    // pipe into a running ffmpeg that encodes while we record
  int width = 0, height = 0; // frame size, fixed for one video
  std::string error;

  // Checked once (running a shell every drawn frame costs time).
  static bool haveFfmpeg() {
    static const bool found = std::system("command -v ffmpeg > /dev/null 2>&1") == 0;
    return found;
  }

  // With ffmpeg: start it now, reading raw frames from a pipe, so nothing goes through the disk
  // (writing a 2560x1400 PNG took 0.15 s, 30x longer than rendering the frame). Without: PNGs.
  void start(const fs::path& runDir, double fps) {
    fs::path videos = runDir / "videos";
    fs::create_directories(videos);
    std::string base = name[0] ? name : "video";
    fs::path file = videos / (base + ".mp4");
    for (int n = 2; fs::exists(file); ++n) file = videos / (base + "_" + std::to_string(n) + ".mp4");  // never overwrite
    startFile(file, fps);
  }
  // Into exactly this MP4 (replaced if it exists; the shot list recorder, shot_list.hpp).
  void startFile(const fs::path& file, double fps) {
    video = file;
    fs::path videos = video.parent_path();
    frames.clear();
    written = 0;
    error.clear();
    width = polyscope::view::bufferWidth, height = polyscope::view::bufferHeight;
    if (haveFfmpeg()) {
      std::signal(SIGPIPE, SIG_IGN);  // if ffmpeg dies, writing fails instead of killing the editor
      char args[96];
      std::snprintf(args, sizeof args, "-f rawvideo -pix_fmt rgba -s %dx%d -framerate %.6g -i -", width, height, fps);
      // vflip: OpenGL rows are bottom-up. scale: H.264 needs even sizes.
      std::string cmd = "ffmpeg -y -loglevel error " + std::string(args) +
                        " -vf 'vflip,scale=trunc(iw/2)*2:trunc(ih/2)*2' -c:v libx264 -pix_fmt yuv420p -crf 18 " +
                        shellQuote(video) + " 2> " + shellQuote(video.string() + ".log");
      ffmpeg = popen(cmd.c_str(), "w");
    }
    if (!ffmpeg) {
      frames = videos / (video.stem().string() + "_frames");
      fs::create_directories(frames);
    }
    active = true;
  }

  // What the camera sees now (no panels, opaque background) becomes the next frame.
  bool capture() {
    polyscope::ScreenshotOptions options;
    options.transparentBackground = false;
    options.includeUI = false;
    if (!ffmpeg) {
      char file[32];
      std::snprintf(file, sizeof file, "frame_%05d.png", written++);
      polyscope::screenshot((frames / file).string(), options);
      return true;
    }
    if (polyscope::view::bufferWidth != width || polyscope::view::bufferHeight != height) {
      error = "the window size changed while recording";
      return false;
    }
    std::vector<unsigned char> image = polyscope::screenshotToBuffer(options);
    if (std::fwrite(image.data(), 1, image.size(), ffmpeg) != image.size()) {
      error = "ffmpeg stopped (see " + video.string() + ".log)";
      return false;
    }
    ++written;
    return true;
  }

  // Close the pipe; ffmpeg encodes the last few frames and exits (well under a second).
  std::string finish() {
    active = false;
    if (!ffmpeg) return "Saved " + std::to_string(written) + " PNG frames to " + frames.string() + " (install ffmpeg for MP4)";
    int status = pclose(ffmpeg);
    ffmpeg = nullptr;
    fs::path log = video.string() + ".log";
    std::string reason = error.empty() ? "" : " Stopped early: " + error + ".";
    if (status != 0) return "ffmpeg failed; see " + log.string() + "." + reason;
    if (fs::exists(log) && fs::file_size(log) == 0) fs::remove(log);
    return "Saved " + video.string() + " (" + std::to_string(written) + " frames)." + reason;
  }
};

// ---------------------------------------------------------------- what is being filmed
// What the camera and the recorder need from the window's content: a replayed run (the editor)
// or a simulation running live (the labs).
struct VideoSource {
  virtual ~VideoSource() = default;
  virtual double time() const = 0;  // s, of the frame shown now
  virtual double fps() const = 0;   // frames per second of the video
  virtual bool next() = 0;          // show the next frame (load or simulate it); false: there is none
  virtual std::vector<const fft::Body*> bodies() const = 0;  // that the camera can follow
  virtual bool canSeek() const { return false; }
  virtual void seek(double) {}      // replay: show the frame at this time ("go to" a keyframe)
  virtual Vec3 velocity(const fft::Body& b) const { return b.velocity; }
  const fft::Body* body(const std::string& id) const {
    for (const fft::Body* b : bodies())
      if (b->id == id) return b;
    return nullptr;
  }
};

// A live simulation as a VideoSource, from a few functions of the lab.
struct LiveSource : VideoSource {
  std::function<double()> now;               // simulated time (s)
  double rate = 30;                          // frames per second
  std::function<void()> advance;             // simulate one frame (1 / rate s)
  std::function<std::vector<const fft::Body*>()> list = [] { return std::vector<const fft::Body*>{}; };
  double time() const override { return now(); }
  double fps() const override { return rate; }
  bool next() override { return advance(), true; }
  std::vector<const fft::Body*> bodies() const override { return list(); }
};

// ---------------------------------------------------------------- camera panel + recording
struct CameraVideo {
  CameraRig camera;
  Recorder recorder;
  std::string status;
  fs::path cameraFile;   // where "Save camera" writes (empty: no button)
  char filter[64] = "";
  double lastTime = -1;  // time of the last camera placement
  int framesLeft = 0;    // still to record
  float seconds = 10;    // live labs: length of the next video

  // First person: Polyscope fades its ground plane out when the camera is low compared with the
  // scene size (below ~10 % of it), so a fly's or fruit's eye would see no ground. In that mode
  // a checkerboard ground of our own (1 m tiles, never fades) is drawn instead.
  bool ownGround = false;
  polyscope::GroundPlaneMode savedGroundMode = polyscope::GroundPlaneMode::TileReflection;
  static constexpr const char* kGround = "first-person ground";

  void lowCameraGround(bool on) {
    if (!on) {
      if (!ownGround) return;
      ownGround = false;
      if (polyscope::hasSurfaceMesh(kGround)) polyscope::removeSurfaceMesh(kGround);
      polyscope::options::groundPlaneMode = savedGroundMode;
      return;
    }
    if (!ownGround) savedGroundMode = polyscope::options::groundPlaneMode;
    ownGround = true;
    polyscope::options::groundPlaneMode = polyscope::GroundPlaneMode::None;
    if (polyscope::hasSurfaceMesh(kGround)) return;  // (re)built after the structures were removed
    auto [lo, hi] = polyscope::state::boundingBox;
    glm::vec3 centre = (lo + hi) * .5f;
    int n = std::max(60, 3 * int(std::ceil(glm::length(hi - lo))));  // tiles per side (1 m each)
    float z = polyscope::options::groundPlaneHeight - .002f, x0 = std::floor(centre.x) - n / 2, y0 = std::floor(centre.y) - n / 2;
    Eigen::MatrixXd v((n + 1) * (n + 1), 3);
    Eigen::MatrixXi f(2 * n * n, 3);
    std::vector<glm::vec3> colours(2 * n * n);
    for (int i = 0; i <= n; ++i)
      for (int k = 0; k <= n; ++k) v.row(i * (n + 1) + k) << x0 + k, y0 + i, z;
    for (int i = 0; i < n; ++i)
      for (int k = 0; k < n; ++k) {
        int a = i * (n + 1) + k, t = 2 * (i * n + k);
        f.row(t) << a, a + 1, a + n + 2;
        f.row(t + 1) << a, a + n + 2, a + n + 1;
        colours[t] = colours[t + 1] = ((i + k) % 2) ? glm::vec3(.62f, .62f, .62f) : glm::vec3(.72f, .72f, .72f);
      }
    auto* ground = polyscope::registerSurfaceMesh(kGround, v, f);
    ground->addFaceColorQuantity("tiles", colours)->setEnabled(true);
  }
  // Back to Polyscope's own ground and clip plane (leaving a replay).
  void release() {
    lowCameraGround(false);
    polyscope::view::nearClip = .005f;
    if (recorder.active) status = recorder.finish();  // keeps what was recorded so far
  }

  void loadCamera() {
    camera = CameraRig{};
    if (!cameraFile.empty() && fs::exists(cameraFile)) {
      std::ifstream in(cameraFile);
      camera.fromJson(json::parse(in));
      status = "Loaded camera from " + cameraFile.string();
    }
  }

  void placeCamera(const VideoSource& s) {
    lowCameraGround(camera.mode == CameraRig::FirstPerson);
    double t = s.time();
    double dt = lastTime >= 0 && t > lastTime && t - lastTime < .2 ? t - lastTime : 0;  // a jump: no smoothing
    lastTime = t;
    const fft::Body* b = s.body(camera.body);
    camera.apply(t, dt, b, b ? s.velocity(*b) : Vec3::Zero());
  }

  // Every drawn frame, before Polyscope draws the scene. Recording: place the camera for the
  // shown frame, capture it, move on exactly one frame (so the video has every frame at the
  // source's fps, however slow capturing or simulating is). Returns true while recording: the
  // caller must not advance the source itself then.
  bool tick(VideoSource& s) {
    placeCamera(s);
    if (!recorder.active) return false;
    bool ok = recorder.capture();
    if (!ok || --framesLeft <= 0 || !s.next()) status = recorder.finish();
    return true;
  }

  // Start recording `frames` frames from the frame shown now into videoDir/videos/<name>.mp4.
  void startRecording(const VideoSource& s, const fs::path& videoDir, int frames) {
    recorder.start(videoDir, s.fps());
    framesLeft = std::max(1, frames);
    camera.adjusting = false;
    lastTime = -1;
    status = "Recording " + (recorder.ffmpeg ? recorder.video : recorder.frames).string();
  }

  // Progress, Stop, ffmpeg warning and the status line. done: frames recorded so far / total.
  void recordingStatus() {
    if (recorder.active) {
      int total = recorder.written + framesLeft;
      ImGui::ProgressBar(float(recorder.written) / std::max(1, total), ImVec2(-1, 0));
      if (ImGui::Button("Stop recording")) status = recorder.finish();
    }
    if (!Recorder::haveFfmpeg()) ImGui::TextColored({1, .6f, .2f, 1}, "ffmpeg not found: you get PNG frames only (see docs/SETUP.md)");
    if (!status.empty()) ImGui::TextWrapped("%s", status.c_str());
  }

  // The whole panel of a live lab: camera, then a video of `seconds` from now. Records into
  // <runs>/videos/<name>.mp4.
  void livePanel(VideoSource& s, const fs::path& runs) {
    ImGui::PushID("camera-video");
    cameraPanel(s);
    ImGui::SeparatorText("Video");
    ImGui::BeginDisabled(recorder.active);
    ImGui::InputText("Name", recorder.name, sizeof recorder.name);
    ImGui::DragFloat("Length (s)", &seconds, .1f, .1f, 600, "%.1f");
    ImGui::EndDisabled();
    ImGui::TextDisabled("Simulates and records from the state shown now (Reset first to start at 0 s):");
    ImGui::TextDisabled("every frame at %.0f fps, window size, no panels, into %s.", s.fps(), (runs / "videos").c_str());
    if (!recorder.active && ImGui::Button("Record video")) startRecording(s, runs, int(std::lround(seconds * s.fps())));
    recordingStatus();
    ImGui::PopID();
  }

  void bodyPicker(const VideoSource& s) {
    ImGui::InputTextWithHint("##camera-body", "search body id", filter, sizeof filter);
    ImGui::BeginChild("bodies", ImVec2(0, 110), true);
    int listed = 0;
    std::vector<const fft::Body*> all = s.bodies();
    if (all.empty()) ImGui::TextDisabled("(no bodies in this scene)");
    for (int pass = 0; pass < 2; ++pass)  // flies and fruit first
      for (const fft::Body* b : all) {
        bool small = b->kind == "fly" || b->kind == "fruit";
        if ((pass == 0) != small || (filter[0] && b->id.find(filter) == std::string::npos) || ++listed > 300) continue;
        std::string label = b->id + (b->kind.empty() ? "" : "  (" + b->kind + ")");
        if (ImGui::Selectable(label.c_str(), camera.body == b->id)) camera.body = b->id, camera.primed = false;
      }
    ImGui::EndChild();
  }

  void cameraPanel(VideoSource& s) {
    CameraRig& c = camera;
    const char* modes[] = {"Free (mouse)", "Fixed shot", "Path", "Follow a body", "First person", "Track a body"};
    if (ImGui::Combo("Mode", &c.mode, modes, 6)) c.primed = false;
    double t = s.time();
    switch (c.mode) {
      case CameraRig::Free:
        ImGui::TextDisabled("The normal Polyscope camera: drag to turn, scroll to zoom.");
        break;
      case CameraRig::Fixed:
        ImGui::Checkbox("Adjust (move the camera freely)", &c.adjusting);
        if (ImGui::Button("Use the current view")) c.fixed = currentShot(t), c.adjusting = false;
        ImGui::SliderFloat("Field of view", &c.fixed.fov, 5, 120, "%.0f deg");
        ImGui::TextDisabled("Tick Adjust, frame the shot with the mouse, press the button.");
        break;
      case CameraRig::Path: {
        ImGui::Checkbox("Adjust (move the camera freely)", &c.adjusting);
        if (s.canSeek()) {
          ImGui::TextDisabled("Tick Adjust, go to a frame, frame the view, add it as a keyframe;");
        } else {
          ImGui::TextDisabled("Tick Adjust, Play or Step to a time, frame the view, add it as a keyframe;");
          ImGui::TextDisabled("then Reset and record: keyframe times are simulated times.");
        }
        ImGui::TextDisabled("Untick to watch: the camera glides through them (spline, zoom eases).");
        if (ImGui::Button(("Add the current view at " + std::to_string(t).substr(0, 5) + " s").c_str())) {
          Shot shot = currentShot(t);
          c.path.erase(std::remove_if(c.path.begin(), c.path.end(), [&](const Shot& k) { return std::abs(k.time - t) < 1e-6; }), c.path.end());
          c.path.push_back(shot);
          std::sort(c.path.begin(), c.path.end(), [](const Shot& a, const Shot& b) { return a.time < b.time; });
        }
        for (size_t i = 0; i < c.path.size(); ++i) {
          ImGui::PushID(int(i));
          ImGui::Text("%.2f s", c.path[i].time);
          ImGui::SameLine();
          ImGui::SetNextItemWidth(90);
          ImGui::SliderFloat("zoom", &c.path[i].fov, 5, 120, "%.0f deg");
          if (s.canSeek()) {
            ImGui::SameLine();
            if (ImGui::SmallButton("go to")) s.seek(c.path[i].time);
          }
          ImGui::SameLine();
          bool erase = ImGui::SmallButton("delete");
          ImGui::PopID();
          if (erase) {
            c.path.erase(c.path.begin() + long(i));
            break;
          }
        }
        if (!c.path.empty() && ImGui::SmallButton("Clear path")) c.path.clear();
        break;
      }
      case CameraRig::Follow:
        ImGui::Text("Following: %s", c.body.empty() ? "(choose a body)" : c.body.c_str());
        bodyPicker(s);
        if (const fft::Body* b = s.body(c.body); b && ImGui::Button("Use the current view as offset"))
          c.offset = polyscope::view::getCameraWorldPosition() - toGlm(b->position), c.primed = false;
        ImGui::DragFloat3("Offset (m)", &c.offset.x, .05f);
        if (const fft::Body* b = s.body(c.body); b && b->radius > 0) {
          bool scaled = c.offsetRadius > 0;
          if (ImGui::Checkbox("Offset grows with the body's radius", &scaled)) c.offsetRadius = scaled ? float(b->radius) : 0, c.primed = false;
        }
        ImGui::SliderFloat("Field of view", &c.followFov, 5, 120, "%.0f deg");
        ImGui::SliderFloat("Smoothing (s)", &c.followSmoothing, 0, 2);
        break;
      case CameraRig::Track:
        ImGui::Text("Looking at: %s", c.body.empty() ? "(choose a body)" : c.body.c_str());
        bodyPicker(s);
        ImGui::Checkbox("Adjust (move the camera freely)", &c.adjusting);
        if (ImGui::Button("Use the current view's position")) c.fixed = currentShot(t), c.path.clear(), c.adjusting = false;
        ImGui::SliderFloat("Field of view", &c.fixed.fov, 5, 120, "%.0f deg");
        ImGui::SliderFloat("Smoothing (s)", &c.followSmoothing, 0, 2);
        ImGui::TextDisabled("Stands still (or moves along the Path keyframes) and turns to the body.");
        break;
      case CameraRig::FirstPerson:
        ImGui::Text("Eyes of: %s", c.body.empty() ? "(choose a body)" : c.body.c_str());
        bodyPicker(s);
        ImGui::SliderFloat("Field of view", &c.firstPersonFov, 20, 120, "%.0f deg");
        ImGui::SliderFloat("Eye height (m)", &c.eyeHeight, -.2f, 1);
        ImGui::SliderFloat("Turn smoothing (s)", &c.lookSmoothing, 0, 2);
        ImGui::Checkbox("Level horizon", &c.levelHorizon);
        ImGui::TextDisabled("Looks where the body moves.");
        break;
    }
    if (!cameraFile.empty()) {
      if (ImGui::Button("Save camera")) {
        fs::create_directories(cameraFile.parent_path());
        std::ofstream(cameraFile) << c.toJson().dump(2) << "\n";
        status = "Saved camera to " + cameraFile.string();
      }
      ImGui::SameLine();
      ImGui::TextDisabled("(%s, loaded next time)", cameraFile.filename().c_str());
    }
  }
};
}  // namespace fft_view
