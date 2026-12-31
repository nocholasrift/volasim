# The sim, the Lee controller, and a planner that flies the drone to the goal
# set in the sim's Command pane. Needs volasim's build/setup.sh sourced, so the
# names below are on PATH. Run with any Procfile runner, e.g. `overmind start`.
#
# To fly with your own planner, copy this file and change the planner line:
# a planner reads goals from the sim and sends trajectories to the controller.
sim:     volasim
control: volasim-lee-control
planner: volasim-goto
