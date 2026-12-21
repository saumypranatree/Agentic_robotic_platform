"""Boots the Isaac Sim Kit application.

This MUST be the first Isaac/omni-related call made by any entrypoint script,
before any other `isaacsim.*` or `omni.*` import -- Kit only becomes
importable after `SimulationApp` has constructed itself. Every other module
in this package does its `isaacsim`/`omni`/`pxr` imports lazily, inside each
function, for exactly this reason: importing this package must be safe even
before the app exists.
"""


def launch_app(headless: bool = True, renderer: str = "RaytracedLighting", livestream: bool = False):
    """livestream=True runs headless but serves the full Isaac Sim UI over
    WebRTC (signaling TCP 49100, media UDP 47998), mirroring NVIDIA's own
    standalone_examples/api/isaacsim.simulation_app/livestream.py."""
    from isaacsim import SimulationApp

    if not livestream:
        return SimulationApp({"headless": headless, "renderer": renderer})

    app = SimulationApp({
        "headless": True,
        "hide_ui": False,
        "renderer": renderer,
        "width": 1280,
        "height": 720,
        "window_width": 1920,
        "window_height": 1080,
        "display_options": 3286,
    })
    from isaacsim.core.utils.extensions import enable_extension

    app.set_setting("/app/window/drawMouse", True)
    # Direct (non-cloud) WebRTC server. The media endpoint it advertises must
    # be the host's primary IP, not loopback: the browser's ICE checks arrive
    # from its LAN-address socket, the server answers from that same address,
    # and a browser expecting answers from 127.0.0.1 discards them.
    app.set_setting("/app/livestream/publicEndpointAddress", _primary_ipv4())
    app.set_setting("/app/livestream/publicEndpointPort", 47998)
    app.set_setting("/app/livestream/fixedHostPort", 47998)
    enable_extension("omni.kit.livestream.webrtc")
    return app


def _primary_ipv4() -> str:
    import socket

    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        try:
            s.connect(("192.0.2.1", 9))  # TEST-NET; UDP connect sends nothing
            return s.getsockname()[0]
        except OSError:
            return "127.0.0.1"
