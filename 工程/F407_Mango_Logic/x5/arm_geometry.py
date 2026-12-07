"""Lengths along the outward rail, measured to the centre of the fruit grip."""

CLAW_LENGTH_MM = 240.0
FRONT_STOWED_MOUNT_XY_MM = (120.0, 140.0)  # Vehicle centre to mount: forward, outward.
EXT_TRAVEL_MM = 200
EXT_TRAVEL_DEG = {3: 12200, 4: 12200}
MAX_PICK_STROKE_MM = {node: EXT_TRAVEL_MM for node in EXT_TRAVEL_DEG}
PC_PICK_AXES = (1, 3, 5)  # lift, extension, jaw of the active arm


def require_pc_pick_axis(node):
    if node not in PC_PICK_AXES:
        raise ValueError(f'ID{node} 已暂停动作。当前采摘使用 ID1 升降、ID3 伸缩、ID5 夹爪。')


def jaw_reach_mm(stroke_mm):
    """Distance from the stowed mount to the current grasp centre."""
    return CLAW_LENGTH_MM + stroke_mm
