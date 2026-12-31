#ifndef SIMULATION_H
#define SIMULATION_H

#include <volasim/args.h>
#include <volasim/event/event_dispatcher.h>
#include <volasim/gui/gui.h>
#include <volasim/sensors/depth_sensor.h>
#include <volasim/sensors/sensor_handoff.h>
#include <volasim/simulation/camera.h>
#include <volasim/simulation/camera_feed.h>
#include <volasim/simulation/command_watchdog.h>
#include <volasim/simulation/entity.h>
#include <volasim/simulation/goal_board.h>
#include <volasim/simulation/input_manager.h>
#include <volasim/simulation/loop_pacer.h>
#include <volasim/simulation/overlay_renderer.h>
#include <volasim/simulation/physics_interface.h>
#include <volasim/simulation/rate_counter.h>
#include <volasim/simulation/shader.h>
#include <volasim/simulation/world_buffer.h>
#include <volasim/simulation/xml_parser.h>
#include <volasim/types.h>

#include <SDL3/SDL.h>
#include <SDL3/SDL_main.h>
#include <SDL3/SDL_opengl.h>

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <list>
#include <mutex>
#include <set>
#include <string>
#include <thread>
#include <unordered_map>

class Simulation {

 public:
  // singleton pattern
  static Simulation& getInstance() {
    static Simulation instance;
    return instance;
  }

  // ~Simulation();

  SDL_AppResult update(void* appstate);
  SDL_AppResult SDLEvent(void* appstate, SDL_Event* event);

  SDL_AppResult initSDL(void** appstate, int argc, char* argv[],
                        const Args& args);
  void          quitSDL(void* appstate, SDL_AppResult result);

  bool isRunning() { return is_running_.load(); }

  void setSimState();

  // Queues the newest command for one drone; the physics thread applies it
  // before its next step. A command for a drone that doesn't exist is dropped.
  void setInput(uint32_t drone_id, const std::string& buffer);

  // Makes `pose` the drone's current goal. Returns false, changing nothing, for
  // a drone that doesn't exist.
  bool requestGoal(uint32_t drone_id, const GoalPose& pose);

  // The current goals, for the comms thread to publish.
  GoalBoard& goals() { return goals_; }

  void submitOverlay(const std::string& topic, TrajectoryData data);

  // Serializes the current dynamic tf (odom -> base_link) for every drone.
  // Physics thread only, alongside setSimState.
  void setTransforms();

  const Camera& camera() const { return cameras_[active_camera]; }
  Camera&       camera() { return cameras_[active_camera]; }

  // Blocks until the world is loaded and the sim is running, or until it is torn
  // down before ever starting. The comms thread calls this once before its loop.
  void waitUntilRunning();

  // Snapshot of the latest serialized simulation state.
  std::unordered_map<uint32_t, std::string> getSimState();

  // Newest frame per sensor, moved out for the comms thread to publish.
  std::vector<SensorFrame> drainSensorFrames();

  // Dynamic tf per drone (odom -> base_link), as serialized TFMessage bytes.
  // Refreshed every physics step alongside the state snapshot.
  std::unordered_map<uint32_t, std::string> getTransforms();

  // Static tf tree per drone (base_link -> each sensor), as serialized TFMessage
  // bytes. Built once at load; the comms thread re-publishes it at a low rate.
  std::unordered_map<uint32_t, std::string> getStaticTransforms();

  EventDispatcher&  getHandler() { return event_handler_; }
  PhysicsInterface& getPhysicsInterface() { return physics_interface_; }

 private:
  Simulation();

  // Steps physics at a fixed rate on its own thread until the sim stops.
  void physicsLoop();

  // Hands the newest command per drone from the comms thread to the dynamics,
  // and cuts the motors of any drone whose commands have stopped. Physics
  // thread only — nothing else may touch a DynamicObject while it is stepping.
  void applyPendingInput();

  [[nodiscard]] bool commandStale(uint32_t drone_id);

  // Composes the fixed base_link -> sensor edges into static_tf_ once, during
  // load, while nothing else touches the scene graph.
  void buildStaticTransforms();

  // Refreshes the GUI's view of the scene: what can be toggled, which camera
  // feeds exist, and where each drone is. Render thread only.
  void collectGuiItems(const WorldSnapshot& poses);

  static constexpr uint8_t kMouseRightClick  = 1;
  static constexpr uint8_t kMouseMiddleClick = 2;
  static constexpr uint8_t kMouseLeftClick   = 3;

  int window_width_;
  int window_height_;

  unsigned int frames_per_sec_;

  double time_;

  std::atomic<bool>       is_running_       = false;
  std::atomic<bool>       is_shutting_down_ = false;
  std::condition_variable running_cv_;
  std::mutex              running_mtx_;

  std::thread physics_thread_;

  // set from the command line; the render loop's rate comes from the world XML
  double physics_step_seconds_{1. / 1000.};

  SensorHandoff sensor_handoff_;

  bool        report_rates_{false};
  RateCounter render_rate_{"render", "fps"};

  Uint64 ms_per_frame_;
  Uint64 frame_start_;

  SDL_Window*   window_{nullptr};
  SDL_GLContext gl_ctx_{nullptr};

  std::unique_ptr<Entity> world_;

  // physics publishes poses here; the render thread reads whole steps at a time
  WorldBuffer world_buffer_;

  // render thread only
  PoseFrames    render_frames_;
  WorldSnapshot render_poses_;  // the blend of those frames, when interpolating

  bool interpolate_{false};

  // Guards the pending commands, the watchdog, and the set of drones already
  // warned about.
  std::mutex                                input_mtx_;
  std::unordered_map<uint32_t, std::string> pending_inputs_;
  CommandWatchdog command_watchdog_{std::chrono::milliseconds(250)};
  // Commands and goals for an unknown drone are dropped, with one warning each.
  std::set<uint32_t> warned_unknown_drones_;

  GoalBoard goals_{GoalBoard::firstSeqFromClock()};

  EventDispatcher&  event_handler_;
  PhysicsInterface& physics_interface_;

  std::vector<Camera> cameras_;
  uint8_t             active_camera{0};

  InputManager input_manager_;

  std::list<GPUSensor> gpu_sensors_;

  Shader shape_shader_;

  OverlayRenderer overlay_renderer_;

  // one per sensor, rendered only while its GUI window is open
  std::vector<CameraFeed> camera_feeds_;

  // render thread only; the item lists are rebuilt in place each frame
  volasim::gui::Gui                gui_;
  std::vector<volasim::gui::Layer> gui_layers_;
  std::vector<volasim::gui::Feed>  gui_feeds_;
  std::vector<volasim::gui::Drone> gui_drones_;

  SimState sim_state_;

  // Dynamic tf (odom -> base_link) per drone, refreshed each physics step.
  SimState tf_state_;

  // Static tf tree (base_link -> sensors) per drone. Written once by
  // buildStaticTransforms() before the physics thread starts, then read-only, so
  // it needs no lock.
  std::unordered_map<uint32_t, std::string> static_tf_;
};

#endif
