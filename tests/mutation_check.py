#!/usr/bin/env python3
"""Checks that the unit tests can actually fail.

Each entry below breaks one behaviour the suite claims to protect, rebuilds, and
expects the tests to go red. A mutation reported as MISSED means the tests pass
with the behaviour broken, so they are not testing what they look like they are.

Usage: python3 tests/mutation_check.py   (from the repo root, after configuring build/)
"""

import subprocess
import sys

# (description, file, code to break, what to break it into)
MUTATIONS = [
    (
        "shortest-path rotation blend",
        "include/volasim/simulation/transform.h",
        "glm::normalize(glm::slerp(a.rotation, b.rotation, alpha))",
        "glm::normalize(glm::lerp(a.rotation, b.rotation, alpha))",
    ),
    (
        "blendFrom actually blends",
        "src/simulation/world_buffer.cpp",
        "    slots_[id].transform   = start != nullptr\n"
        "                                 ? lerp(*start, target.transform, alpha)\n"
        "                                 : target.transform;",
        "    slots_[id].transform   = target.transform;",
    ),
    (
        "recycled buffer is cleared",
        "src/simulation/world_buffer.cpp",
        "  back_.invalidate();",
        "  // back_.invalidate();",
    ),
    (
        "snapshot invalidation",
        "src/simulation/world_buffer.cpp",
        "  for (Slot& slot : slots_) {\n    slot.valid = false;\n  }",
        "  // no-op",
    ),
    (
        "previous step is retained on publish",
        "src/simulation/world_buffer.cpp",
        "    prev_.swap(curr_);\n    curr_.swap(back_);",
        "    curr_.swap(back_);",
    ),
    (
        "interpolation alpha is clamped",
        "src/simulation/world_buffer.cpp",
        "std::clamp(elapsed / step_seconds, 0., 1.)",
        "(elapsed / step_seconds)",
    ),
    (
        "pacer keeps a fixed schedule",
        "include/volasim/simulation/loop_pacer.h",
        "    next_ += step_;",
        "    next_ = now + step_;",
    ),
    (
        "pacer drops missed steps",
        "include/volasim/simulation/loop_pacer.h",
        "    if (next_ < now) {\n"
        "      dropped_ += static_cast<unsigned int>((now - next_) / step_) + 1;\n"
        "      next_     = now + step_;\n"
        "    }\n\n",
        "",
    ),
    (
        "numeric flag bounds",
        "include/volasim/args.h",
        "  if (!std::isfinite(number) || number < min || number > max) {",
        "  if (number <= 0.) {",
    ),
    (
        "command timeout lower bound",
        "include/volasim/args.h",
        "inline constexpr double kMinCmdTimeoutMs = 1.;",
        "inline constexpr double kMinCmdTimeoutMs = 0.;",
    ),
    (
        "topic parse rejects ids with trailing junk",
        "include/volasim/comms/interface.h",
        "  if (error != std::errc() || ptr != end) {",
        "  if (error != std::errc()) {",
    ),
    (
        "an empty VOLASIM_SIM_HOST means ipc",
        "include/volasim/comms/interface.h",
        "  if (host == nullptr || *host == '\\0') {",
        "  if (host == nullptr) {",
    ),
    (
        "a working directory with definitions/ wins",
        "include/volasim/asset_root.h",
        '  if (std::filesystem::is_directory(cwd / "definitions")) {\n    return std::nullopt;\n  }\n',
        "",
    ),
    (
        "a relative world is kept findable after moving",
        "include/volasim/asset_root.h",
        "  if (path.is_relative() && std::filesystem::exists(cwd / path)) {",
        "  if (false) {",
    ),
    (
        "a new goal replaces the current one",
        "include/volasim/simulation/goal_board.h",
        "    goals_[drone_id] = {drone_id, pose};",
        "    goals_.try_emplace(drone_id, DroneGoal{drone_id, pose});",
    ),
    (
        "a goal with any non-finite field is refused",
        "include/volasim/simulation/goal_board.h",
        "  return std::isfinite(pose.x) && std::isfinite(pose.y) &&\n"
        "         std::isfinite(pose.z) && std::isfinite(pose.yaw);",
        "  return std::isfinite(pose.x) && std::isfinite(pose.y) &&\n"
        "         std::isfinite(pose.z);",
    ),
    (
        "a drone id must be all digits",
        "standalone/include/drone_id.h",
        "error != std::errc{} || ptr != end",
        "error != std::errc{}",
    ),
    (
        "changed goals are reported once",
        "include/volasim/simulation/goal_board.h",
        "    changed_.clear();",
        "    // changed_.clear();",
    ),
    (
        "silence makes a drone stale",
        "include/volasim/simulation/command_watchdog.h",
        "          !drone.last_command || now - *drone.last_command > timeout_;",
        "          !drone.last_command;",
    ),
    (
        "watchdog reports each transition once",
        "include/volasim/simulation/command_watchdog.h",
        "      if (stale != drone.stale) {",
        "      if (true) {",
    ),
    (
        "past its end a trajectory hovers",
        "controller/include/types.h",
        "    hover.jerk     = Eigen::Vector3d::Zero();\n",
        "",
    ),
    (
        "past its end a trajectory stops rotating",
        "controller/include/types.h",
        "    hover.w        = Eigen::Vector3d::Zero();\n",
        "",
    ),
    (
        "between samples attitude interpolates",
        "controller/include/types.h",
        ".slerp(u, Eigen::Quaterniond(b.rot))",
        ".slerp(0., Eigen::Quaterniond(b.rot))",
    ),
    (
        "between samples a trajectory interpolates",
        "controller/include/types.h",
        "        return interpolate(states[i - 1], states[i], t);",
        "        return states[i - 1];",
    ),
    (
        "interpolated yaw goes the short way round",
        "controller/include/types.h",
        "u * std::remainder(b.yaw - a.yaw, 2. * M_PI)",
        "u * (b.yaw - a.yaw)",
    ),
    (
        "a min-snap move ends with no jerk",
        "controller/include/minsnap_generator.h",
        "840. * tau - 5040. * t2 + 8400. * t3 - 4200. * t4",
        "840. * tau - 5040. * t2 + 8400. * t3 - 4000. * t4",
    ),
    (
        "a min-snap duration respects the acceleration limit",
        "controller/include/minsnap_generator.h",
        "return s2At(0.1 * (5. - std::sqrt(5.)));",
        "return s2At(0.5);",
    ),
    (
        "motor update is exact at any step size",
        "include/volasim/vehicles/motor.h",
        "      closed_up_      = -std::expm1(-dt / time_constant_up_);\n"
        "      closed_down_    = -std::expm1(-dt / time_constant_down_);",
        "      closed_up_      = dt / time_constant_up_;\n"
        "      closed_down_    = dt / time_constant_down_;",
    ),
    (
        "spin-up and spin-down use their own time constants",
        "include/volasim/vehicles/motor.h",
        "spinning_up ? closed_up_ : closed_down_",
        "spinning_up ? closed_down_ : closed_up_",
    ),
    (
        "a propeller's angle integrates its speed exactly",
        "include/volasim/vehicles/motor.h",
        "+= command_ * dt + gap * time_constant * closed;",
        "+= speed_ * dt;",
    ),
    (
        "yaw gives way when the rotors saturate",
        "include/volasim/vehicles/rotor.h",
        "  return tilted + largestFit(tilted, yaw, rotors) * yaw;",
        "  return tilted + yaw;",
    ),
    (
        "roll and pitch give way when the rotors saturate",
        "include/volasim/vehicles/rotor.h",
        "lift + largestFit(lift, tilt, rotors) * tilt;",
        "lift + tilt;",
    ),
    (
        "a share gives way before a rotor passes max thrust",
        "include/volasim/vehicles/rotor.h",
        "k = std::min(k, (max_thrust - base[i]) / share[i]);",
        "k = std::min(k, 1.);",
    ),
    (
        "a share gives way before a rotor goes below zero thrust",
        "include/volasim/vehicles/rotor.h",
        "k = std::min(k, base[i] / -share[i]);",
        "k = std::min(k, 1.);",
    ),
    (
        "a command that isn't a number stops the motor",
        "include/volasim/vehicles/motor.h",
        "std::isfinite(speed) ? std::clamp(speed, 0., max_speed_) : 0.",
        "std::clamp(speed, 0., max_speed_)",
    ),
    (
        "a short step's mean square avoids cancellation",
        "include/volasim/vehicles/motor.h",
        "      closed_up_      = -std::expm1(-dt / time_constant_up_);",
        "      closed_up_      = 1. - std::exp(-dt / time_constant_up_);",
    ),
    (
        "the decay is recomputed when the step size changes",
        "include/volasim/vehicles/motor.h",
        "    if (dt != decay_dt_) {",
        "    if (decay_dt_ == 0.) {",
    ),
    (
        "a step's mean squared speed includes the lag",
        "include/volasim/vehicles/motor.h",
        "gap * gap * 0.5 * time_constant * closed_sq",
        "gap * gap * time_constant * closed_sq",
    ),
    (
        "a rotor's thrust comes from its speed, not its command",
        "include/volasim/vehicles/rotor.h",
        "  double thrust() const { return propeller.thrust(motor.speed()); }",
        "  double thrust() const { return propeller.thrust(motor.command()); }",
    ),
    (
        "the physics step applies thrust averaged over the step",
        "include/volasim/vehicles/rotor.h",
        "    return propeller.thrust_coeff * motor.meanSquareSpeed();",
        "    return propeller.thrust(motor.speed());",
    ),
    (
        "a layout that can't torque about every axis is refused",
        "include/volasim/vehicles/rotor.h",
        "  if (decomposition.rank() < 4) {",
        "  if (false) {",
    ),
    (
        "motor command is capped at max speed",
        "include/volasim/vehicles/motor.h",
        "std::clamp(speed, 0., max_speed_)",
        "std::max(speed, 0.)",
    ),
    (
        "negative thrust stops the propeller",
        "include/volasim/vehicles/propeller.h",
        "std::max(thrust, 0.)",
        "thrust",
    ),
    (
        "rotor drag reacts against the spin",
        "include/volasim/vehicles/rotor.h",
        "spin == Spin::kCounterClockwise ? 1. : -1.",
        "spin == Spin::kCounterClockwise ? -1. : 1.",
    ),
    (
        "thrust lever arm",
        "include/volasim/vehicles/rotor.h",
        "position.cross(thrust * Eigen::Vector3d::UnitZ())",
        "(thrust * Eigen::Vector3d::UnitZ()).cross(position)",
    ),
]


FLAGS_FILE = "build/tests/CMakeFiles/volasim_tests.dir/flags.make"
BINARY = "build/volasim_tests_mutation"

SOURCES = [
    "tests/main.cpp",
    "tests/test_args.cpp",
    "tests/test_transform.cpp",
    "tests/test_world_buffer.cpp",
    "tests/test_loop_pacer.cpp",
    "tests/test_topics.cpp",
    "tests/test_goal_board.cpp",
    "tests/test_command_watchdog.cpp",
    "tests/test_asset_root.cpp",
    "tests/test_drone_id.cpp",
    "tests/test_motor.cpp",
    "tests/test_rotor.cpp",
    "tests/test_trajectory.cpp",
    "src/simulation/world_buffer.cpp",
]


def compile_flags():
    """Flags CMake uses for the test target, so this compiles what CMake would.

    Requires build/ to have been configured at least once.
    """
    defines, includes, flags = "", "", ""
    with open(FLAGS_FILE) as handle:
        for line in handle:
            if line.startswith("CXX_DEFINES ="):
                defines = line.split("=", 1)[1]
            elif line.startswith("CXX_INCLUDES ="):
                includes = line.split("=", 1)[1]
            elif line.startswith("CXX_FLAGS ="):
                flags = line.split("=", 1)[1]

    return (defines + " " + includes + " " + flags).split()


def write(path, text):
    with open(path, "w") as handle:
        handle.write(text)


def build_and_run(flags):
    """Compiles the suite in one shot and runs it.

    Deliberately not an incremental build: mutating a header and rebuilding
    left the odd object holding the previous edit, and a mutation judged
    against a stale binary reports whatever the last build happened to say.
    Compiling every translation unit each time costs a few seconds and removes
    the question entirely.
    """
    build = subprocess.run(
        ["c++"] + flags + SOURCES + ["-o", BINARY], capture_output=True, text=True
    )
    if build.returncode != 0:
        return None

    return subprocess.run([BINARY], capture_output=True, text=True)


def main():
    # With a red baseline every mutation looks caught, because the tests were
    # already failing before anything was broken.
    flags = compile_flags()

    baseline = build_and_run(flags)
    if baseline is None:
        print("baseline does not build; fix that before mutating")
        return 1
    if baseline.returncode != 0:
        print("baseline tests already fail; fix that before mutating")
        return 1

    missed = []

    for name, path, original_code, broken_code in MUTATIONS:
        with open(path) as handle:
            original = handle.read()

        if original_code not in original:
            print(f"  SKIPPED  {name}: code has moved, update this mutation")
            missed.append(name)
            continue

        write(path, original.replace(original_code, broken_code, 1))
        try:
            result = build_and_run(flags)
        finally:
            write(path, original)

        if result is None:
            # the compiler rejected the break, which protects the behaviour too
            print(f"  caught   {name} (does not compile when broken)")
        elif result.returncode != 0:
            print(f"  caught   {name}")
        else:
            print(f"  MISSED   {name}")
            missed.append(name)

    # A restore that did not take would leave the tree broken while every
    # mutation above still reported a tidy result.
    restored = build_and_run(flags)
    if restored is None or restored.returncode != 0:
        print("\ntree is not clean after restoring; check for a failed restore")
        if restored is not None:
            print(restored.stdout[-2000:])
        return 1

    if missed:
        print(f"\n{len(missed)} mutation(s) not caught: {', '.join(missed)}")
        return 1

    print(f"\nall {len(MUTATIONS)} mutations caught")
    return 0


if __name__ == "__main__":
    sys.exit(main())
