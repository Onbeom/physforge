"""Runs before the program: MuJoCo computes only, so its drawing part (OpenGL, glfw) is not bundled."""
import os

os.environ["MUJOCO_GL"] = "disable"         # also where the user has set egl or glfw for other programs
