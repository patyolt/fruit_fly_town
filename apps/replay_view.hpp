// Replay of a run in Polyscope (no simulation: the saved poses are shown), cameras (free, fixed
// shot, path, follow a body, first person from a body) and video recording (frame by frame to
// PNG, then ffmpeg to MP4). Used by the editor (fruit_fly_town.cpp); only drawing, no physics.
// See README.md, "Replay, cameras and videos".
#pragma once
#include "fft/io/SceneIO.hpp"
#include "scene_view.hpp"
#include <imgui.h>
#include <polyscope/screenshot.h>
#include <polyscope/surface_mesh.h>
#include <polyscope/view.h>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <map>
#include <string>
#include <vector>

namespace fft_view {
namespace fs = std::filesystem;
using nlohmann::json;

inline glm::vec3 toGlm(const Vec3& v) { return {float(v.x()), float(v.y()), float(v.z())}; }
inline Vec3 vec3(const json& a) { return Vec3(a[0].get<double>(), a[1].get<double>(), a[2].get<double>()); }
inline std::string shellQuote(const fs::path& p) { return "'" + p.string() + "'"; }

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
  enum Mode { Free, Fixed, Path, Follow, FirstPerson };
  int mode = Free;
  Shot fixed;
  std::vector<Shot> path;        // keyframes, sorted by time
  std::string body;              // followed / first-person body id
  glm::vec3 offset{-2.5f, -2.5f, 1.5f};  // follow: camera position minus the body's position
  float followFov = 50, followSmoothing = .3f;  // s, how long the camera takes to catch up
  float firstPersonFov = 75, eyeHeight = 0, lookSmoothing = .3f;
  bool levelHorizon = true;      // first person: look horizontally (no bobbing with the hops)
  bool adjusting = false;        // fixed / path: leave the mouse camera free to set up shots

  // state between frames
  bool primed = false;
  glm::vec3 position{0}, target{0}, look{1, 0, 0};

  json toJson() const {
    json keys = json::array();
    for (const auto& k : path) keys.push_back(shotToJson(k));
    return {{"mode", mode}, {"fixed", shotToJson(fixed)}, {"path", keys}, {"body", body},
            {"offset", {offset.x, offset.y, offset.z}}, {"follow_fov", followFov},
            {"follow_smoothing", followSmoothing}, {"first_person_fov", firstPersonFov},
            {"eye_height", eyeHeight}, {"look_smoothing", lookSmoothing}, {"level_horizon", levelHorizon}};
  }
  void fromJson(const json& j) {
    mode = j.value("mode", int(Free));
    if (j.contains("fixed")) fixed = shotFromJson(j["fixed"]);
    path.clear();
    for (const auto& k : j.value("path", json::array())) path.push_back(shotFromJson(k));
    body = j.value("body", std::string());
    if (j.contains("offset")) offset = {j["offset"][0].get<float>(), j["offset"][1].get<float>(), j["offset"][2].get<float>()};
    followFov = j.value("follow_fov", followFov);
    followSmoothing = j.value("follow_smoothing", followSmoothing);
    firstPersonFov = j.value("first_person_fov", firstPersonFov);
    eyeHeight = j.value("eye_height", eyeHeight);
    lookSmoothing = j.value("look_smoothing", lookSmoothing);
    levelHorizon = j.value("level_horizon", levelHorizon);
    primed = false;
  }

  Shot pathShot(double t) const {
    if (path.size() == 1 || t <= path.front().time) return path.front();
    if (t >= path.back().time) return path.back();
    size_t i = 0;
    while (path[i + 1].time < t) ++i;
    const Shot &a = path[i > 0 ? i - 1 : 0], &b = path[i], &c = path[i + 1], &d = path[std::min(i + 2, path.size() - 1)];
    float u = float((t - b.time) / (c.time - b.time));
    Shot s;
    s.position = catmullRom(a.position, b.position, c.position, d.position, u);
    s.target = catmullRom(a.target, b.target, c.target, d.target, u);
    float smooth = u * u * (3 - 2 * u);  // zoom eases in and out
    s.fov = b.fov + (c.fov - b.fov) * smooth;
    return s;
  }

  // Place the camera at replay time t. dt: time since the previous placement (0 after a jump:
  // no smoothing). `b`: the chosen body (follow / first person) and its velocity.
  void apply(double t, double dt, const fft::Body* b, const Vec3& velocity) {
    float nearClip = mode == FirstPerson ? .01f / std::max(polyscope::state::lengthScale, 1e-3f) : .005f;
    if (polyscope::view::nearClip != nearClip) polyscope::view::nearClip = nearClip;  // see small things close up
    if (mode == Free || (adjusting && (mode == Fixed || mode == Path))) return;
    if (mode == Fixed) return applyShot(fixed.position, fixed.target, fixed.fov);
    if (mode == Path) {
      if (path.empty()) return;
      Shot s = pathShot(t);
      return applyShot(s.position, s.target, s.fov);
    }
    if (!b) return;
    glm::vec3 p = toGlm(b->position);
    auto blend = [&](float tau) { return primed && dt > 0 ? float(1 - std::exp(-dt / std::max(tau, 1e-3f))) : 1.f; };
    if (mode == Follow) {
      float a = blend(followSmoothing);
      position += (p + offset - position) * a;
      target += (p - target) * a;
      primed = true;
      return applyShot(position, target, followFov);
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
    applyShot(eye, eye + look, firstPersonFov);
  }
};

// ---------------------------------------------------------------- the replayed run
struct Replay {
  bool active = false;
  fs::path dir;          // run folder; empty: the editor's current run (in memory, not saved yet)
  std::string label;
  fft::Scene scene;      // the run's start state; poses are overwritten from the frames
  json frames = json::array();
  std::map<std::string, int> index;  // body id -> index in scene.bodies
  int frame = 0;
  double clock = 0;      // fractional frames carried over between drawn frames
  bool playing = false, loop = false;
  float speed = 1;

  void open(const fft::Scene& s, json f, fs::path d, std::string l) {
    scene = s, frames = std::move(f), dir = std::move(d), label = std::move(l);
    index.clear();
    for (int i = 0; i < int(scene.bodies.size()); ++i) index[scene.bodies[i].id] = i;
    active = true, playing = false, clock = 0;
    rebuild(scene);
    show(0);
  }
  int last() const { return int(frames.size()) - 1; }
  double time(int k) const { return frames[std::clamp(k, 0, last())]["time"].get<double>(); }
  double fps() const { return frames.size() > 1 ? 1 / std::max(1e-6, time(1) - time(0)) : 30; }

  // Show frame k: the saved poses, no physics. Eaten fruit has radius 0 and is hidden.
  void show(int k) {
    frame = std::clamp(k, 0, last());
    for (const auto& b : frames[frame]["bodies"]) {
      auto it = index.find(b["id"].get<std::string>());
      if (it == index.end()) continue;
      fft::Body& body = scene.bodies[it->second];
      const auto &p = b["position"], &q = b["rotation"];
      body.position = vec3(p);
      body.rotation = Eigen::Quaterniond(q[0].get<double>(), q[1].get<double>(), q[2].get<double>(), q[3].get<double>());
      body.radius = b.value("radius", body.radius);
      body.removed = body.shape == "sphere" && body.radius <= 0;
    }
    update(scene);
  }
  // A body's velocity at the shown frame (difference to the previous frame).
  Vec3 velocity(const std::string& id) const {
    if (frame == 0) return Vec3::Zero();
    auto at = [&](int k) -> Vec3 {
      for (const auto& b : frames[k]["bodies"])
        if (b["id"] == id) return vec3(b["position"]);
      return Vec3::Zero();
    };
    return (at(frame) - at(frame - 1)) / std::max(1e-6, time(frame) - time(frame - 1));
  }
  const fft::Body* body(const std::string& id) const {
    auto it = index.find(id);
    return it == index.end() ? nullptr : &scene.bodies[it->second];
  }
};

// ---------------------------------------------------------------- video recording
struct Recorder {
  bool active = false;
  char name[64] = "video";
  int first = 0, last = -1;  // frame range (last < 0: to the end)
  int written = 0;
  fs::path frames, video;    // PNG folder and the MP4 it becomes

  static bool haveFfmpeg() { return std::system("command -v ffmpeg > /dev/null 2>&1") == 0; }

  void start(const fs::path& runDir) {
    fs::path videos = runDir / "videos";
    std::string base = name[0] ? name : "video";
    video = videos / (base + ".mp4");
    for (int n = 2; fs::exists(video); ++n) video = videos / (base + "_" + std::to_string(n) + ".mp4");  // never overwrite
    frames = videos / (video.stem().string() + "_frames");
    fs::create_directories(frames);
    written = 0;
    active = true;
  }
  // Save what the camera sees now (no panels, opaque background) as the next PNG.
  void capture() {
    char file[32];
    std::snprintf(file, sizeof file, "frame_%05d.png", written++);
    polyscope::ScreenshotOptions options;
    options.transparentBackground = false;
    options.includeUI = false;
    polyscope::screenshot((frames / file).string(), options);
  }
  // Encode the PNGs to H.264 MP4 in the background (the editor stays usable), then delete them.
  std::string finish(double fps) {
    active = false;
    if (!haveFfmpeg()) return "Saved " + std::to_string(written) + " PNG frames to " + frames.string() + " (install ffmpeg for MP4)";
    char rate[32];
    std::snprintf(rate, sizeof rate, "%.6g", fps);
    std::string cmd = "(ffmpeg -y -loglevel error -framerate " + std::string(rate) + " -i " +
                      shellQuote(frames / "frame_%05d.png") +
                      " -vf 'scale=trunc(iw/2)*2:trunc(ih/2)*2' -c:v libx264 -pix_fmt yuv420p -crf 18 " + shellQuote(video) +
                      " && rm -rf " + shellQuote(frames) + ") > " + shellQuote(video.string() + ".log") + " 2>&1; " +
                      "[ -s " + shellQuote(video.string() + ".log") + " ] || rm -f " + shellQuote(video.string() + ".log") + ") &";
    cmd = "(" + cmd;
    if (std::system(cmd.c_str()) != 0) return "Could not start ffmpeg; the PNG frames are in " + frames.string();
    return "Recorded " + std::to_string(written) + " frames; encoding " + video.string() + " (a few seconds)";
  }
};

// ---------------------------------------------------------------- panel and per-frame update
struct ReplayView {
  Replay replay;
  CameraRig camera;
  Recorder recorder;
  std::string status;
  char filter[64] = "";
  double lastTime = -1;  // replay time of the last camera placement

  // First person: Polyscope fades its ground plane out when the camera is low compared with the
  // scene size (below ~10 % of it), so a fly's or fruit's eye would see no ground. In that mode
  // the replay draws its own checkerboard ground (1 m tiles, never fades) instead.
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
    if (polyscope::hasSurfaceMesh(kGround)) return;  // (re)built after a rebuild of the scene
    auto [lo, hi] = polyscope::state::boundingBox;
    glm::vec3 centre = (lo + hi) * .5f;
    int n = std::max(60, 3 * int(std::ceil(glm::length(hi - lo))));  // tiles per side (1 m each)
    float z = float(replay.scene.ground_z) - .002f, x0 = std::floor(centre.x) - n / 2, y0 = std::floor(centre.y) - n / 2;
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
  // Leaving the replay: Polyscope's own ground and clip plane again.
  void close() {
    lowCameraGround(false);
    polyscope::view::nearClip = .005f;
    replay.active = false;
    recorder.active = false;
  }

  fs::path cameraFile() const { return replay.dir / "cameras.json"; }
  void loadCamera() {
    camera = CameraRig{};
    if (!replay.dir.empty() && fs::exists(cameraFile())) {
      std::ifstream in(cameraFile());
      camera.fromJson(json::parse(in));
      status = "Loaded camera from " + cameraFile().string();
    }
  }

  // Every drawn frame. Recording: place the camera for the shown frame, capture it, move on one
  // frame (so the video has every frame at the run's fps, however slow the capture). Otherwise:
  // play in real time (times `speed`) and place the camera.
  void tick(double wallDt) {
    if (!replay.active) return;
    if (recorder.active) {
      placeCamera();
      recorder.capture();
      int end = recorder.last < 0 ? replay.last() : std::min(recorder.last, replay.last());
      if (replay.frame >= end) status = recorder.finish(replay.fps());
      else replay.show(replay.frame + 1);
      return;
    }
    if (replay.playing) {
      replay.clock += wallDt * replay.speed * replay.fps();
      int steps = int(replay.clock);
      replay.clock -= steps;
      int next = replay.frame + steps;
      if (next > replay.last()) next = replay.loop ? next % (replay.last() + 1) : replay.last(), replay.playing = replay.loop;
      if (next != replay.frame) replay.show(next);
    }
    placeCamera();
  }

  void placeCamera() {
    lowCameraGround(camera.mode == CameraRig::FirstPerson);
    double t = replay.time(replay.frame);
    double dt = lastTime >= 0 && t > lastTime && t - lastTime < .2 ? t - lastTime : 0;  // a jump: no smoothing
    lastTime = t;
    camera.apply(t, dt, replay.body(camera.body), replay.velocity(camera.body));
  }

  // The panel. saveRun: saves the editor's current run and returns its folder (for videos and
  // camera files of a run that is not saved yet).
  template <class SaveRun>
  void panel(SaveRun saveRun) {
    Replay& r = replay;
    ImGui::Text("Replaying %s: frame %d / %d, %.2f s", r.label.c_str(), r.frame + 1, r.last() + 1, r.time(r.frame));
    ImGui::BeginDisabled(recorder.active);
    if (ImGui::Button(r.playing ? "Pause##replay" : "Play##replay")) {
      if (!r.playing && r.frame >= r.last()) r.show(0);
      r.playing = !r.playing;
    }
    ImGui::SameLine();
    if (ImGui::Button("|<")) r.show(0);
    ImGui::SameLine();
    if (ImGui::Button("<")) r.show(r.frame - 1);
    ImGui::SameLine();
    if (ImGui::Button(">")) r.show(r.frame + 1);
    ImGui::SameLine();
    ImGui::Checkbox("Loop", &r.loop);
    int shown = r.frame + 1;
    if (ImGui::SliderInt("Frame", &shown, 1, r.last() + 1)) r.show(shown - 1);
    ImGui::SliderFloat("Speed", &r.speed, .1f, 4, "%.2fx");
    ImGui::EndDisabled();

    ImGui::SeparatorText("Camera");
    cameraPanel();

    ImGui::SeparatorText("Video");
    ImGui::InputText("Name", recorder.name, sizeof recorder.name);
    int range[2] = {recorder.first + 1, recorder.last < 0 ? r.last() + 1 : recorder.last + 1};
    if (ImGui::DragInt2("Frames from / to", range, .2f, 1, r.last() + 1)) {
      recorder.first = std::clamp(range[0], 1, r.last() + 1) - 1;
      recorder.last = std::clamp(range[1], recorder.first + 1, r.last() + 1) - 1;
    }
    ImGui::TextDisabled("Records what the camera shows (Free: move it with the mouse while recording),");
    ImGui::TextDisabled("one PNG per frame at %.0f fps, window size, no panels; then ffmpeg makes an MP4.", r.fps());
    if (!recorder.active && ImGui::Button("Record video")) {
      if (r.dir.empty()) {  // the current run: save it first, so the video sits next to it
        r.dir = saveRun();
        r.label = r.dir.filename().string();
      }
      recorder.start(r.dir);
      camera.adjusting = false;
      r.playing = false;
      r.show(recorder.first);
      lastTime = -1;
      status = "Recording into " + recorder.frames.string();
    }
    if (recorder.active) {
      int end = recorder.last < 0 ? r.last() : recorder.last;
      ImGui::ProgressBar(float(r.frame - recorder.first) / std::max(1, end - recorder.first), ImVec2(-1, 0));
      if (ImGui::Button("Stop recording")) status = recorder.finish(r.fps());
    }
    if (!Recorder::haveFfmpeg()) ImGui::TextColored({1, .6f, .2f, 1}, "ffmpeg not found: you get PNG frames only (see README)");
    if (!status.empty()) ImGui::TextWrapped("%s", status.c_str());
  }

  void bodyPicker() {
    ImGui::InputTextWithHint("##camera-body", "search body id", filter, sizeof filter);
    ImGui::BeginChild("bodies", ImVec2(0, 110), true);
    int listed = 0;
    for (int pass = 0; pass < 2; ++pass)  // flies and fruit first
      for (const auto& b : replay.scene.bodies) {
        bool small = b.kind == "fly" || b.kind == "fruit";
        if ((pass == 0) != small || (filter[0] && b.id.find(filter) == std::string::npos) || ++listed > 300) continue;
        if (ImGui::Selectable((b.id + "  (" + b.kind + ")").c_str(), camera.body == b.id)) camera.body = b.id, camera.primed = false;
      }
    ImGui::EndChild();
  }

  void cameraPanel() {
    CameraRig& c = camera;
    const char* modes[] = {"Free (mouse)", "Fixed shot", "Path", "Follow a body", "First person"};
    if (ImGui::Combo("Mode", &c.mode, modes, 5)) c.primed = false;
    double t = replay.time(replay.frame);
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
        ImGui::TextDisabled("Tick Adjust, go to a frame, frame the view, add it as a keyframe;");
        ImGui::TextDisabled("untick to watch: the camera glides through them (spline, zoom eases).");
        if (ImGui::Button(("Add the current view at " + std::to_string(t).substr(0, 5) + " s").c_str())) {
          Shot s = currentShot(t);
          c.path.erase(std::remove_if(c.path.begin(), c.path.end(), [&](const Shot& k) { return std::abs(k.time - t) < 1e-6; }), c.path.end());
          c.path.push_back(s);
          std::sort(c.path.begin(), c.path.end(), [](const Shot& a, const Shot& b) { return a.time < b.time; });
        }
        for (size_t i = 0; i < c.path.size(); ++i) {
          ImGui::PushID(int(i));
          ImGui::Text("%.2f s", c.path[i].time);
          ImGui::SameLine();
          ImGui::SetNextItemWidth(90);
          ImGui::SliderFloat("zoom", &c.path[i].fov, 5, 120, "%.0f deg");
          ImGui::SameLine();
          if (ImGui::SmallButton("go to")) {
            int k = 0;
            while (k < replay.last() && replay.time(k) < c.path[i].time - 1e-9) ++k;
            replay.show(k);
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
        bodyPicker();
        if (const fft::Body* b = replay.body(c.body); b && ImGui::Button("Use the current view as offset"))
          c.offset = polyscope::view::getCameraWorldPosition() - toGlm(b->position), c.primed = false;
        ImGui::DragFloat3("Offset (m)", &c.offset.x, .05f);
        ImGui::SliderFloat("Field of view", &c.followFov, 5, 120, "%.0f deg");
        ImGui::SliderFloat("Smoothing (s)", &c.followSmoothing, 0, 2);
        break;
      case CameraRig::FirstPerson:
        ImGui::Text("Eyes of: %s", c.body.empty() ? "(choose a body)" : c.body.c_str());
        bodyPicker();
        ImGui::SliderFloat("Field of view", &c.firstPersonFov, 20, 120, "%.0f deg");
        ImGui::SliderFloat("Eye height (m)", &c.eyeHeight, -.2f, 1);
        ImGui::SliderFloat("Turn smoothing (s)", &c.lookSmoothing, 0, 2);
        ImGui::Checkbox("Level horizon", &c.levelHorizon);
        ImGui::TextDisabled("Looks where the body moves.");
        break;
    }
    if (!replay.dir.empty()) {
      if (ImGui::Button("Save camera")) {
        std::ofstream(cameraFile()) << c.toJson().dump(2) << "\n";
        status = "Saved camera to " + cameraFile().string();
      }
      ImGui::SameLine();
      ImGui::TextDisabled("(cameras.json in the run folder, loaded when the run is replayed)");
    } else {
      ImGui::TextDisabled("Camera settings are saved with the run (Save run first).");
    }
  }
};
}  // namespace fft_view
