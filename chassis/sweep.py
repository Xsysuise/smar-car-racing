"""Batched open-loop sensitivity experiment. Requires PyTorch, CPU or CUDA."""

import argparse
import json
from math import atan, cos, degrees, pi, sin

from competition import course
from competition.mission import LIMIT
from fusion.kinematics import WHEELBASE, REAR_OFFSET
from .lab import commands, rear_curve
from .model import Chassis


def batch(torch, bay, device):
    # The same deterministic perturbations are used in each leg, no assumed
    # probability distribution or race success rate. Positions reset at stops.
    linear = lambda a, b, n: torch.linspace(a, b, n, device=device, dtype=torch.float64)
    grid = torch.cartesian_prod(
        linear(-0.5, 1.5, 9), linear(-0.4, 0.4, 9), linear(0.96, 1.04, 9), linear(0.9, 1.1, 9)
    )
    shift, bias, gain, scale = (v[:, None] for v in grid.T)
    model = Chassis()
    start = course.START
    times = torch.zeros_like(scale)
    worst = torch.zeros_like(scale)
    legs = []
    for leg in course.course(bay):
        path = rear_curve(start, leg)
        ticks = list(commands(model, path, leg.speed))
        dt, angle = torch.tensor(
            [(t, degrees(atan(WHEELBASE * w / leg.speed)) * 6) for t, w in ticks],
            device=device, dtype=grid.dtype
        ).T
        v = model.predict(leg.speed, 0).speed
        # For path error assume distance feedback stops at the intended arc
        # length. Independently evaluate timing at the perturbed wheel speed.
        ds = dt * v
        servo = 1100 - model.trim
        pwm = (servo + angle + shift * (angle.abs() > 1e-9)).floor().clamp(800, 1460)
        steer = ((pwm - servo) * (gain / 6) + bias) * (pi / 180)
        dyaw = ds * steer.tan() / WHEELBASE
        heading = path[0].yaw + dyaw.cumsum(1)
        direction = heading - dyaw / 2
        chord = ds * torch.sinc(dyaw / (2 * pi))
        yaw = heading[:, -1:]
        x = path[0].x + (direction.cos() * chord).sum(1, keepdim=True) + REAR_OFFSET * yaw.cos()
        y = path[0].y + (direction.sin() * chord).sum(1, keepdim=True) + REAR_OFFSET * yaw.sin()
        error = torch.hypot(x - leg.target.x, y - leg.target.y)
        worst = torch.maximum(worst, error)
        inv = 1 / model.acceleration + 1 / model.deceleration
        length = ds.abs().sum()
        peak = torch.minimum(abs(v) * scale, (2 * length / inv).sqrt())
        times += model.latency + length / peak + peak * inv / 2 + max(leg.dwell, 0.30)
        legs.append(dict(key=leg.key, max_end_error_m=error.max().item(),
                         stock_m=error.reshape(9, 9, 9, 9)[2, 4, 4, 4].item(),
                         corrected_m=error.reshape(9, 9, 9, 9)[4, 4, 4, 4].item()))
        start = leg.target
    bounds = worst.reshape(9, -1).amax(dim=1)
    selected = bounds.argmin().item()
    return dict(bay=bay, cases=grid.size(0), fastest_s=times.min().item(),
                slowest_s=times.max().item(), reserve_s=LIMIT - times.max().item(),
                recommended_simulation_offset_pwm=grid.reshape(9, -1, 4)[selected, 0, 0].item(),
                worst_m_by_offset=bounds.tolist(), legs=legs)


def main():
    parser = argparse.ArgumentParser(description="固定参数网格批量评估，禁止写入实车标定")
    parser.add_argument("--device", choices=("cuda", "cpu"), default="cuda")
    args = parser.parse_args()
    import torch

    if args.device == "cuda" and not torch.cuda.is_available():
        parser.error("没有可用的 CUDA 设备，可选 --device cpu")
    if args.device == "cpu":
        torch.set_num_threads(min(4, torch.get_num_threads()))
    print(json.dumps(dict(
        device=torch.cuda.get_device_name() if args.device == "cuda" else "cpu",
        offset_pwm=[-0.5 + i * 0.25 for i in range(9)],
        routes=[batch(torch, bay, args.device) for bay in "AB"]
    ), indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
