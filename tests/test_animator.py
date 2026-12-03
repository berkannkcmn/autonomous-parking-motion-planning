import matplotlib

matplotlib.use("Agg")

from PIL import Image  # noqa: E402

from src.environment.parking_env import ParkingEnv  # noqa: E402
from src.visualization.animator import animate_path  # noqa: E402


def _straight_path(env, n):
    x, y, yaw = env.start
    return [(x - 0.05 * i, y, yaw, -1) for i in range(n)]


def test_frame_stride_keeps_the_last_pose_and_view_zooms(tmp_path):
    env = ParkingEnv.from_scenario("parallel_easy")
    path = _straight_path(env, 10)
    out = tmp_path / "a.gif"
    anim = animate_path(env, path, save_path=out, show=False, frame_stride=4, dpi=40,
                        view=(15.0, 25.0, 0.0, 8.0))
    assert Image.open(out).n_frames == 4  # poses 0, 4, 8 and the last one (9)
    ax = anim._fig.axes[0]
    assert ax.get_xlim() == (15.0, 25.0)


def test_vehicle_is_red_only_on_a_real_collision():
    env = ParkingEnv.from_scenario("parallel_easy")
    env.safety_margin = 5.0  # inflated footprint collides everywhere
    anim = animate_path(env, _straight_path(env, 2), show=False)
    anim._func(0)
    body = [p for p in anim._fig.axes[0].patches if p.get_alpha() == 0.6][-1]
    assert body.get_facecolor()[:3] != matplotlib.colors.to_rgb("tab:red")
