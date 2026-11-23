"""Encoder-only planar odometry for the PC yaw-control development stage.

Left/right encoder counts are independent inputs. This estimates heading,
yaw rate and XY position; it does NOT measure true heading under tire slip.
The initial nominal track width is 16 in (0.4064 m). Calibrate an effective
track width using independent heading measurements during commissioning.
"""
import math

TRACK_WIDTH_M = 0.4064

class EncoderOdometry:
    def __init__(self, radius_m, counts_per_rev, track_width_m=TRACK_WIDTH_M):
        if not all(math.isfinite(v) and v > 0 for v in (radius_m, counts_per_rev, track_width_m)):
            raise ValueError('Invalid encoder odometry geometry')
        self.radius_m = radius_m
        self.counts_per_rev = counts_per_rev
        self.track_width_m = track_width_m
        self.reset()

    def reset(self):
        self.left_counts = 0
        self.right_counts = 0
        self.left_travel_m = 0.0
        self.right_travel_m = 0.0
        self.left_speed_m_s = 0.0
        self.right_speed_m_s = 0.0
        self.forward_speed_m_s = 0.0
        self.yaw_rad = 0.0
        self.yaw_rate_rad_s = 0.0
        self.x_m = 0.0
        self.y_m = 0.0

    def update(self, left_counts, right_counts, dt):
        if not math.isfinite(dt) or dt <= 0:
            raise ValueError('Invalid odometry interval')
        if not isinstance(left_counts, int) or not isinstance(right_counts, int):
            raise ValueError('Encoder counts must be integers')
        meters_per_count = 2.0 * math.pi * self.radius_m / self.counts_per_rev
        dl = (left_counts - self.left_counts) * meters_per_count
        dr = (right_counts - self.right_counts) * meters_per_count
        self.left_counts, self.right_counts = left_counts, right_counts
        self.left_travel_m += dl
        self.right_travel_m += dr
        self.left_speed_m_s = dl / dt
        self.right_speed_m_s = dr / dt
        ds = (dl + dr) / 2.0
        dpsi = (dr - dl) / self.track_width_m
        heading_mid = self.yaw_rad + dpsi / 2.0
        self.x_m += ds * math.cos(heading_mid)
        self.y_m += ds * math.sin(heading_mid)
        self.yaw_rad += dpsi
        self.yaw_rate_rad_s = dpsi / dt
        self.forward_speed_m_s = ds / dt

    def snapshot(self):
        return dict(left_encoder_counts=self.left_counts,
                    right_encoder_counts=self.right_counts,
                    left_travel_m=self.left_travel_m,
                    right_travel_m=self.right_travel_m,
                    left_speed_m_s=self.left_speed_m_s,
                    right_speed_m_s=self.right_speed_m_s,
                    forward_speed_m_s=self.forward_speed_m_s,
                    heading_rad=self.yaw_rad,
                    heading_deg=math.degrees(self.yaw_rad),
                    yaw_rate_rad_s=self.yaw_rate_rad_s,
                    x_m=self.x_m, y_m=self.y_m,
                    wheel_radius_m=self.radius_m,
                    track_width_m=self.track_width_m,
                    heading_source='encoder_odometry',
                    slip_correction_enabled=False)
