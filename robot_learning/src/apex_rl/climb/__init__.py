"""Continuous-gait stair climber (2026-12-03).

``gait``   parametric reference motion: ripple gait (two legs in the air,
           one per side), the body moving without stops, corner-free swing
           curves, footholds kept inside a safe band of every tread.
``run``    plays a reference in the simulation through the firmware limiter
           with foot-switch gated touchdowns, and scores it (hard failures:
           chassis/camera contact, tilt, fall).
"""
