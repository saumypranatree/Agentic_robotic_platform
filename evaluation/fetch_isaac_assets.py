"""Download the Isaac Sim robot and camera USD folders used by the evaluation into assets/isaac/ (git-ignored).

    python3 evaluation/fetch_isaac_assets.py            # skips files that are already there with the right size

Source: NVIDIA's public Isaac asset bucket. Layout is kept (assets/isaac/<version>/Isaac/...), so relative references
between folders still resolve."""
import concurrent.futures as cf
import sys
import urllib.parse
import urllib.request
import xml.etree.ElementTree as ET
from pathlib import Path

BUCKET = "https://omniverse-content-production.s3-us-west-2.amazonaws.com/"
OUT = Path(__file__).resolve().parents[1] / "assets" / "isaac"
NS = {"s": "http://s3.amazonaws.com/doc/2006-03-01/"}

_R = "5.0/Isaac/Robots/"
ROBOTS = {
    "ur3": "UniversalRobots/ur3/ur3.usd", "ur3e": "UniversalRobots/ur3e/ur3e.usd", "ur5": "UniversalRobots/ur5/ur5.usd",
    "ur5e": "UniversalRobots/ur5e/ur5e.usd", "ur10": "UniversalRobots/ur10/ur10.usd", "ur10e": "UniversalRobots/ur10e/ur10e.usd",
    "ur16e": "UniversalRobots/ur16e/ur16e.usd", "ur20": "UniversalRobots/ur20/ur20.usd", "ur30": "UniversalRobots/ur30/ur30.usd",
    "franka": "FrankaRobotics/FrankaPanda/franka.usd", "fr3": "FrankaRobotics/FrankaFR3/fr3.usd",
    "factory_franka": "FrankaRobotics/FactoryFranka/factory_franka.usd", "so100": "RobotStudio/so100/so100.usd",
    "so101_new_calib": "RobotStudio/so101_new_calib/so101_new_calib.usd", "lite6": "Ufactory/lite6/lite6.usd",
    "uf850": "Ufactory/uf850/uf850.usd", "xarm6": "Ufactory/xarm6/xarm6.usd", "xarm7": "Ufactory/xarm7/xarm7.usd",
    "rs007l": "Kawasaki/RS007L/rs007l_onrobot_rg2.usd", "rs007n": "Kawasaki/RS007N/rs007n_onrobot_rg2.usd",
    "rs013n": "Kawasaki/RS013N/rs013n_onrobot_rg2.usd", "rs025n": "Kawasaki/RS025N/rs025n_onrobot_rg2.usd",
    "rs080n": "Kawasaki/RS080N/rs080n_onrobot_rg2.usd", "cobotta900": "Denso/CobottaPro900/cobotta_pro_900.usd",
    "cobotta1300": "Denso/CobottaPro1300/cobotta_pro_1300.usd", "crx10ial": "Fanuc/CRX10IAL/crx10ial.usd",
    "festo": "Festo/FestoCobot/festo_cobot.usd", "rizon4": "Flexiv/Rizon4/flexiv_rizon4.usd",
    "gen3n7": "Kinova/Gen3/gen3n7_instanceable.usd", "kr210": "Kuka/KR210_L150/kr210_l150.usd",
    "sawyer": "RethinkRobotics/Sawyer/sawyer_instanceable.usd", "tm12": "Techman/TM12/tm12.usd", "z1": "Unitree/Z1/z1.usd",
    "dofbot": "Yahboom/Dofbot/dofbot.usd", "nex10": "Yasakawa Motoman/NEX10/NEX10.usd",
    "ridgeback_franka": "Clearpath/RidgebackFranka/ridgeback_franka.usd", "ridgeback_ur5": "Clearpath/RidgebackUr/ridgeback_ur5.usd",
}
ROBOTS = {k: _R + v for k, v in ROBOTS.items()}
_C5, _C6 = "5.0/Isaac/Sensors/", "6.0/Isaac/Sensors/"
CAMERAS = {
    "gemini335": _C5 + "Orbbec/Gemini335/orbbec_gemini_335.usd", "gemini335l": _C5 + "Orbbec/Gemini335L/orbbec_gemini_335L.usd",
    "femtomega": _C5 + "Orbbec/FemtoMega/orbbec_femtomega_v1.0.usd", "zedxmini": _C5 + "Stereolabs/ZED_X_mini/ZED_X_Mini.usdc",
    "oakdprowpoe": _C6 + "Luxonis/OAK-D_Pro_W_PoE/oak_d_pro_w_poe.usd", "oakdtof": _C6 + "Luxonis/OAK-D_ToF/oak_d_tof.usd",
    "oak4dwide": _C6 + "Luxonis/OAK4-D_Wide/oak4_d_wide.usd",
    "sg2_h100": _C5 + "Sensing/SG2/H100F1A/SG2-AR0233C-5200-G2A-H100F1A.usd",
    "sg2_h60": _C5 + "Sensing/SG2/H60YA/Camera_SG2_OX03CC_5200_GMSL2_H60YA.usd",
    "sg3_h190": _C5 + "Sensing/SG3/H190XA/SG3S-ISX031C-GMSL2F-H190XA.usd",
    "sg5_h100": _C5 + "Sensing/SG5/H100SA/SG5-IMX490C-5300-GMSL2-H110SA.usd",
    "sg8_h120": _C5 + "Sensing/SG8/H120YA/SG8S-AR0820C-5300-G2A-H120YA.usd",
    "sg8_h30": _C5 + "Sensing/SG8/H30YA/SG8S-AR0820C-5300-G2A-H30YA.usd",
    "sg8_h60": _C5 + "Sensing/SG8/H60SA/SG8S-AR0820C-5300-G2A-H60SA.usd",
}


def listing(folder: str) -> list[tuple[str, int]]:
    """(key, size) of every file under Assets/Isaac/<folder>/, without thumbnails."""
    out, token = [], None
    while True:
        query = {"list-type": "2", "prefix": f"Assets/Isaac/{folder}/", **({"continuation-token": token} if token else {})}
        root = ET.fromstring(urllib.request.urlopen(BUCKET + "?" + urllib.parse.urlencode(query), timeout=60).read())
        for c in root.findall("s:Contents", NS):
            key, size = c.find("s:Key", NS).text, int(c.find("s:Size", NS).text)
            if size and "/.thumbs/" not in key:
                out.append((key, size))
        token = root.findtext("s:NextContinuationToken", None, NS)
        if not token:
            return out


def fetch(item) -> int:
    key, size = item
    target = OUT / key.removeprefix("Assets/Isaac/")
    if not target.resolve().is_relative_to(OUT.resolve()):
        raise ValueError(f"unsafe key {key!r}")
    if target.is_file() and target.stat().st_size == size:
        return 0
    target.parent.mkdir(parents=True, exist_ok=True)
    part = target.with_name(target.name + ".part")
    with urllib.request.urlopen(BUCKET + urllib.parse.quote(key), timeout=120) as r, open(part, "wb") as f:
        while chunk := r.read(1 << 20):
            f.write(chunk)
    if part.stat().st_size != size:
        raise IOError(f"{key}: got {part.stat().st_size} of {size} bytes")
    part.rename(target)
    return size


def main(extra: list[str]) -> int:
    folders = extra or sorted({p.rsplit("/", 1)[0] for p in [*ROBOTS.values(), *CAMERAS.values()]})
    with cf.ThreadPoolExecutor(12) as pool:
        files = sorted({i for found in pool.map(listing, folders) for i in found})
        got = sum(pool.map(fetch, files))
    print(f"{len(folders)} folders, {len(files)} files, {sum(s for _, s in files) / 1e6:.0f} MB; downloaded {got / 1e6:.0f} MB")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
