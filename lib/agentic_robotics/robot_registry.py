"""Config-driven registry of robot arms the platform can onboard and control.

Adding a new arm means adding one RobotSpec here (or a URDF path) -- no changes
to the onboarding, controller, or scene code. Joint limits below are read from
each robot's own URDF; payload figures that are vendor-quoted rather than
measured locally are marked as such.
"""
from dataclasses import dataclass, field, replace
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
MODELS_DIR = REPO_ROOT / "models"
USD_DIR = REPO_ROOT / "usd" / "robots"


@dataclass(frozen=True)
class JointSpec:
    name: str
    lower: float  # rad (or m for prismatic)
    upper: float
    effort: float  # N*m (or N for prismatic)
    velocity: float  # rad/s (or m/s)
    unit: str = "rad"  # "rad" for revolute, "m" for prismatic (drives the dashboard label/step)


@dataclass(frozen=True)
class RobotSpec:
    key: str
    display_name: str
    joints: tuple  # tuple[JointSpec, ...], base -> tip order
    fixed_base: bool
    home_position: tuple  # rad, same order as joints
    urdf_path: Path | None = None
    usd_path: Path | None = None
    nucleus_relative_path: str | None = None  # resolved against get_assets_root_path()
    mount_prim: str = "/World"
    payload_kg: float | None = None
    payload_source: str = ""
    notes: str = ""

    @property
    def joint_names(self):
        return tuple(j.name for j in self.joints)

    @property
    def num_dof(self):
        return len(self.joints)


SO101 = RobotSpec(
    key="so101",
    display_name="SO-101 (TheRobotStudio / Hugging Face LeRobot)",
    urdf_path=MODELS_DIR / "so101" / "urdf" / "so101.urdf",
    usd_path=USD_DIR / "so101" / "so101.usd",  # local cache; generated on first URDF-import fallback run
    nucleus_relative_path="/Isaac/Robots/RobotStudio/so101_new_calib/so101_new_calib.usd",
    mount_prim="/World/SO101",
    fixed_base=True,
    joints=(
        JointSpec("shoulder_pan", -1.91986, 1.91986, 10.0, 10.0),
        JointSpec("shoulder_lift", -1.74533, 1.74533, 10.0, 10.0),
        JointSpec("elbow_flex", -1.69000, 1.69000, 10.0, 10.0),
        JointSpec("wrist_flex", -1.65806, 1.65806, 10.0, 10.0),
        JointSpec("wrist_roll", -2.74385, 2.84121, 10.0, 10.0),
        JointSpec("gripper", -0.17453, 1.74533, 10.0, 10.0),
    ),
    home_position=(0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
    payload_kg=0.25,
    payload_source="Feetech STS3215 servos are rated well under 1 kg at this reach; no vendor payload spec published. Treat as an estimate, not a spec.",
    notes=(
        "Open hardware (Apache-2.0). NVIDIA's own Isaac Sim 5.0 Nucleus asset server hosts a "
        "ready-made USD (verified reachable via omni.client.stat -- Result.OK) and is preferred "
        "when the network is up. The local URDF (+ meshes, same repo) is the offline fallback, "
        "imported fresh on first run and cached under usd/robots/so101/."
    ),
)

REBOT_RS = RobotSpec(
    key="rebot_rs",
    display_name="Seeed reBot Arm B601 (RS)",
    urdf_path=MODELS_DIR / "rebot_rs" / "urdf" / "ReBot_Arm_RS.urdf",
    usd_path=USD_DIR / "rebot_rs" / "ReBot_Arm_RS_oak4d_D.usd",
    mount_prim="/World/RebotRS",
    fixed_base=True,
    joints=(
        JointSpec("joint1", -2.80, 2.80, 36.0, 50.0),
        JointSpec("joint2", 0.00, 3.14, 36.0, 50.0),
        JointSpec("joint3", 0.00, 3.14, 36.0, 50.0),
        JointSpec("joint4", -1.57, 1.57, 14.0, 40.0),
        JointSpec("joint5", -1.57, 1.57, 14.0, 40.0),
        JointSpec("joint6", -3.14, 3.14, 14.0, 40.0),
    ),
    home_position=(0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
    payload_kg=2.5,
    payload_source="Vendor-quoted (Seeed product listing), not independently verified on this machine.",
    notes=(
        "The bundled USD is the oak4d_D camera variant (gripper removed, OAK-D Pro camera "
        "fixed on) -- 6 movable joints, 5.9963 kg total mass, verified 9/9 on import "
        "(see usd/robots/rebot_rs/verify_results.json). A raw single-step position command "
        "to this USD drove joint2 to ~149 N*m against its 36 N*m limit -- always command it "
        "through smooth interpolated trajectories, never a single apply_action jump.\n"
        "Measured directly (controller_demo_rebot_rs.json): holding the all-zero home pose "
        "pins joint3's effort at exactly -36.0 N*m and joint4's at exactly 14.0 N*m -- their "
        "own effort limits -- so both sag (0.27 rad / 0.49 rad) and stay there regardless of "
        "gain (tested 12x and 150x of effort) or gravity-compensation feedforward (also "
        "clipped at the same drive maxForce). This is this specific camera-equipped build "
        "genuinely needing more torque than its rated joint3/4 motors to hold a fully-extended "
        "pose against gravity -- a real property of the hardware, not a controller bug. A "
        "folded/vertical home pose (lower gravity moment on those joints) would very likely "
        "avoid it; that pose hasn't been derived or tested yet."
    ),
)

# The same reBot RS arm, from the newer ReBot_Arm_RS.usd (base/physics/robot/sensor
# layers, gripper prismatic joints present). Arm joint names, limits and efforts were
# read from that USD and match REBOT_RS, so only identity and asset paths differ.
REBOT_RS_NEW = replace(
    REBOT_RS,
    key="rebot_rs_new",
    display_name="Seeed reBot Arm B601 (RS, new USD)",
    usd_path=USD_DIR / "rebot_rs_new" / "ReBot_Arm_RS.usd",
    mount_prim="/World/RebotRSNew",
    # Gripper limits are from the USD (and the URDF: effort 500, velocity 10). Which
    # end of the range is open vs closed has not been confirmed.
    joints=REBOT_RS.joints
    + (
        JointSpec("gripper_joint1", 0.0, 0.05, 500.0, 10.0, unit="m"),
        JointSpec("gripper_joint2", 0.0, 0.0715, 500.0, 10.0, unit="m"),
    ),
    home_position=REBOT_RS.home_position + (0.0, 0.0),
    notes="Added from the user's ReBot_Arm_RS.usd: 6 arm joints plus 2 prismatic gripper joints, all read from the USD.",
)

ROBOTS = {spec.key: spec for spec in (SO101, REBOT_RS, REBOT_RS_NEW)}


def get_robot(key: str) -> RobotSpec:
    try:
        return ROBOTS[key]
    except KeyError:
        raise KeyError(f"Unknown robot '{key}'. Known robots: {sorted(ROBOTS)}") from None
