"""Prints overshoot, final error and settling time for each move in a log.

Settled = within 20 mm and 0.05 rad, under 0.05 m/s, for 0.25 s.
"""

import csv
import math
import sys

from .controller import wrap_angle


def split_moves(rows):
    open_moves, moves = {}, []
    for r in rows:
        robot = r["robot_id"]
        move = open_moves.get(robot)
        if move:
            last = move[-1]
            same = r["request_id"] == last["request_id"] and r["movement"] == last["movement"] and \
                math.hypot(r["goal_x"] - move[0]["goal_x"], r["goal_y"] - move[0]["goal_y"]) < 0.01 and \
                abs(wrap_angle(r["goal_theta"] - move[0]["goal_theta"])) < 0.01 and \
                r["t"] - last["t"] < 0.3
        if not move or not same:
            move = open_moves[robot] = []
            moves.append(move)
        move.append(r)
    return moves


def measure(move):
    first, end = move[0], move[-1]["t"]
    gx, gy, gth = first["goal_x"], first["goal_y"], first["goal_theta"]
    dx, dy = gx - first["x"], gy - first["y"]
    dist = math.hypot(dx, dy)
    turn = wrap_angle(gth - first["theta"])

    def pos_error(r):
        return math.hypot(gx - r["x"], gy - r["y"])

    def turn_error(r):
        return abs(wrap_angle(gth - r["theta"]))

    past = [((r["x"] - gx) * dx + (r["y"] - gy) * dy) / dist for r in move] if dist > 0.02 else [0.0]
    past_turn = [wrap_angle(r["theta"] - gth) * math.copysign(1, turn) for r in move
                 if turn_error(r) < math.pi / 2] if abs(turn) > 0.05 else []
    settled, since = None, None
    for r in move:
        if pos_error(r) < 0.02 and turn_error(r) < 0.05 and r["speed"] < 0.05:
            since = r["t"] if since is None else since
            if r["t"] - since >= 0.25:
                settled = since - first["t"]
                break
        else:
            since = None
    tail = [r for r in move if r["t"] > end - 0.5]
    return {
        "robot": int(first["robot_id"]), "request": int(first["request_id"]), "distance_m": dist,
        "turn_rad": turn, "overshoot_mm": 1000 * max(0.0, *past, 0.0),
        "turn_overshoot_rad": max([0.0, *past_turn]),
        "final_error_mm": 1000 * sum(map(pos_error, tail)) / len(tail),
        "final_turn_error_rad": sum(map(turn_error, tail)) / len(tail),
        "settled_s": settled,
    }


def main():
    if len(sys.argv) != 2:
        sys.exit("usage: ros2 run aim_motion analyze <log.csv>")
    with open(sys.argv[1], newline="") as f:
        rows = [{k: float(v) for k, v in r.items()} for r in csv.DictReader(f)]
    print(f"{'robot':>5} {'req':>3} {'dist m':>7} {'turn':>6} | {'overshoot mm':>12} "
          f"{'final err mm':>12} | {'turn over':>9} {'turn err':>8} | settled s")
    for move in split_moves(rows):
        m = measure(move)
        settled = "never" if m["settled_s"] is None else f"{m['settled_s']:.2f}"
        print(f"{m['robot']:5d} {m['request']:3d} {m['distance_m']:7.2f} {m['turn_rad']:6.2f} | "
              f"{m['overshoot_mm']:12.1f} {m['final_error_mm']:12.1f} | "
              f"{m['turn_overshoot_rad']:9.3f} {m['final_turn_error_rad']:8.3f} | {settled}")


if __name__ == "__main__":
    main()
