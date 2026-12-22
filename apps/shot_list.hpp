// fft_app --replay RUN --record-shots SHOTS.json --video-dir DIR: records a list of shots of a
// run, each with its own camera (camera_video.hpp's CameraRig JSON), into DIR/<name>.mp4 plus
// DIR/<name>.camera.json (the camera of every recorded frame, for other renderers), without a
// window, then exits. Only drawing, no physics. See docs/USER_GUIDE.md, "Replay, cameras and videos".
#pragma once
#include "replay_view.hpp"
#include <chrono>
#include <map>
#include <thread>

namespace fft_view {

struct ShotList {
  // One shot. first/last: run frames, 0-based here (the file and the replay say 1-based).
  struct Item {
    std::string name;
    int first = 0, last = 0;
    double hold = 0;  // s: first == last, the camera moves for this long on the frozen frame
    json camera;
    std::string key;  // the shot's JSON: re-recorded with --watch when it changes
  };

  fs::path file, dir;
  std::string only;    // record only this shot
  bool watch = false;  // after recording, re-record shots whose entry in the file changed
  int width = 1280, height = 720;
  std::vector<Item> items;
  bool failed = false;

  // The shot file: {"resolution": [W, H], "shots": [{"name", "frames": [A, B] (1-based, as
  // the replay shows them), "hold_seconds" (only with A == B), "camera": CameraRig JSON}]}.
  void load() {
    std::ifstream in(file);
    if (!in) throw std::runtime_error("Cannot read " + file.string());
    json j = json::parse(in);
    if (j.contains("resolution")) width = j["resolution"][0].get<int>(), height = j["resolution"][1].get<int>();
    items.clear();
    for (const auto& s : j.at("shots")) {
      Item it;
      it.name = s.at("name").get<std::string>();
      it.first = s.at("frames")[0].get<int>() - 1, it.last = s.at("frames")[1].get<int>() - 1;
      it.hold = s.value("hold_seconds", 0.);
      it.camera = s.at("camera");
      it.key = s.dump();
      std::string what = "shot " + it.name + ": ";
      if (it.name.empty() || it.name.find('/') != std::string::npos) throw std::runtime_error(what + "needs a file name");
      if (it.first < 0 || it.last < it.first) throw std::runtime_error(what + "frames must be [A, B] with 1 <= A <= B");
      if (it.hold > 0 && it.first != it.last) throw std::runtime_error(what + "hold_seconds needs frames [A, A]");
      for (const auto& other : items)
        if (other.name == it.name) throw std::runtime_error(what + "the name is used twice");
      items.push_back(std::move(it));
    }
    if (!only.empty() && std::none_of(items.begin(), items.end(), [&](const Item& i) { return i.name == only; }))
      throw std::runtime_error("No shot named " + only + " in " + file.string());
    stamp = fs::last_write_time(file);
  }

  // Once per drawn frame (Polyscope's callback): records one frame of the current shot.
  // Ends the window (polyscope::unshow) when everything is recorded (without --watch).
  void tick(ReplayView& v) {
    Replay& r = v.replay;
    r.playing = false;
    try {
      if (!ready) {
        if (r.water.has() && r.water.stride() > 1 && r.water.preloaded() < r.water.frames()) return;
        ready = true;
        plan();
      }
      if (!current) {
        if (queue.empty() && !watch) return polyscope::unshow();
        if (queue.empty()) return poll();
        begin(r, items[queue.front()]);
      }
      step(r);
    } catch (const std::exception& e) {
      std::fprintf(stderr, "%s\n", e.what());
      if (recorder.active) recorder.finish();
      current = nullptr;
      if (!queue.empty()) queue.erase(queue.begin());
      failed = true;
      if (!watch) polyscope::unshow();
    }
  }

 private:
  std::vector<size_t> queue;                   // shots still to record
  std::map<std::string, std::string> recorded;  // name -> key of its last recording
  fs::file_time_type stamp;
  bool ready = false;  // the water is in memory
  const Item* current = nullptr;
  CameraRig camera;
  Recorder recorder;
  json cameras;  // the camera of every recorded frame
  int out = 0, total = 0;
  double fps = 30;
  std::chrono::steady_clock::time_point started;

  void plan() {
    queue.clear();
    for (size_t i = 0; i < items.size(); ++i)
      if ((only.empty() || items[i].name == only) && recorded[items[i].name] != items[i].key) queue.push_back(i);
  }
  // --watch: the shot file changed: record the shots that changed (resolution: needs a restart).
  void poll() {
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    if (!fs::exists(file) || fs::last_write_time(file) == stamp) return;
    stamp = fs::last_write_time(file);
    int w = width, h = height;
    try {
      load();
    } catch (const std::exception& e) {
      std::fprintf(stderr, "%s (waiting for the next change)\n", e.what());
      return;
    }
    if (w != width || h != height) std::fprintf(stderr, "resolution changes need a restart; keeping %dx%d\n", w, h);
    width = w, height = h;
    plan();
    std::printf("%s changed: %zu shot(s) to record\n", file.c_str(), queue.size());
    std::fflush(stdout);
  }

  void begin(Replay& r, const Item& it) {
    camera = CameraRig{};
    camera.fromJson(it.camera);
    camera.adjusting = false;
    if (camera.mode == CameraRig::Free) throw std::runtime_error("shot " + it.name + ": camera mode free cannot be recorded");
    bool needsBody = camera.mode == CameraRig::Follow || camera.mode == CameraRig::FirstPerson || camera.mode == CameraRig::Track;
    if (needsBody && !r.body(camera.body)) throw std::runtime_error("shot " + it.name + ": no body " + camera.body + " in the run");
    if ((camera.mode == CameraRig::Path) && camera.path.empty()) throw std::runtime_error("shot " + it.name + ": path without keyframes");
    if (it.last > r.last()) throw std::runtime_error("shot " + it.name + ": the run has only " + std::to_string(r.last() + 1) + " frames");
    fps = r.fps();
    total = it.hold > 0 ? std::max(1, int(std::lround(it.hold * fps))) : it.last - it.first + 1;
    out = 0;
    cameras = json::array();
    fs::create_directories(dir);
    recorder.startFile(dir / (it.name + ".mp4"), fps);
    started = std::chrono::steady_clock::now();
    current = &it;
  }

  void step(Replay& r) {
    const Item& it = *current;
    int k = it.first == it.last ? it.first : it.first + out;
    if (r.frame != k) r.show(k);
    const fft::Body* b = r.body(camera.body);
    camera.apply(out / fps, out > 0 ? 1 / fps : 0, b, b ? r.velocity(b->id) : Vec3::Zero());
    if (!camera.placed) throw std::runtime_error("shot " + it.name + ": the camera could not be placed");
    const Shot& s = camera.used;
    // Near clip plane from the distance to what is filmed (Polyscope's default, 0.5 % of the
    // scene size, is over a metre here and would cut close-ups of flies).
    // Far clip plane from the scene size: by default Polyscope takes it from the distance to its
    // view centre, which lookAt keeps from earlier views and which collapses when a moving camera
    // passes it (empty frames).
    polyscope::view::viewRelativeMode = polyscope::ViewRelativeMode::LengthRelative;
    float distance = glm::length(s.target - s.position);
    polyscope::view::nearClip = std::clamp(.1f * distance, .02f, 1.f) / std::max(polyscope::state::lengthScale, 1e-3f);
    cameras.push_back({{"out", out},
                       {"run_frame", k + 1},
                       {"position", {s.position.x, s.position.y, s.position.z}},
                       {"target", {s.target.x, s.target.y, s.target.z}},
                       {"fov", s.fov}});
    if (!recorder.capture()) throw std::runtime_error("shot " + it.name + ": " + recorder.error);
    if (++out < total) return;
    std::string result = recorder.finish();
    std::ofstream(dir / (it.name + ".camera.json"))
        << json{{"name", it.name}, {"fps", fps}, {"resolution", {recorder.width, recorder.height}}, {"frames", cameras}}.dump(1) << '\n';
    double took = std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
    std::printf("shot %-28s run frames %4d-%4d (%.2f-%.2f s), %4d frames = %5.2f s of video, recorded in %5.1f s: %s\n", it.name.c_str(),
                it.first + 1, it.last + 1, r.time(it.first), r.time(it.last), total, total / fps, took, result.c_str());
    std::fflush(stdout);
    recorded[it.name] = it.key;
    queue.erase(queue.begin());
    current = nullptr;
  }
};
}  // namespace fft_view
