"""Loopback dashboard. No command client or externally selected file paths."""

import asyncio
import base64
import io
import time
from pathlib import Path

from aiohttp import web
from PIL import Image

from ..adapters.rollio_observer import RollioObserver
from ..core.config_validator import check_url
from ..core.rollio_paths import ensure_rollio_root
from ..core.types import SubtaskNotReadyError
from .sources import diagnostics, episode, joints, review_state
from .voice import PHRASES, Speech

HERE = Path(__file__).resolve().parent
CACHE = HERE.parent / "runs/dashboard"
THREE = HERE / "node_modules/three"
FILES = {
    "/icons.js": HERE / "node_modules/lucide/dist/umd/lucide.min.js",
    "/": HERE / "static/index.html",
    "/three.js": THREE / "build/three.module.min.js",
    "/orbit.js": THREE / "examples/jsm/controls/OrbitControls.js",
    "/rounded.js": THREE / "examples/jsm/geometries/RoundedBoxGeometry.js",
}
FILES.update(
    {"/" + s: HERE / "static" / s for s in ("ui.css", "main.js", "scene.js", "voice.js", "pcm.js")}
)


def public_config(cfg):
    h = cfg.policies.book_cup_h50_pending
    try:
        step = h.selected_branch().checkpoint_step
    except SubtaskNotReadyError:
        step = None
    task = cfg.task_contracts.arrange_book_and_cup
    return dict(
        selected=h.selected,
        step=step,
        stable=task.stable_s,
        auto=task.allow_auto_commit,
        model=cfg.evaluator_valen.model,
        calibration=cfg.evaluator_valen.calibration.status,
        modes=cfg.task_tools.tools["arrange_book_and_cup"].allow_modes,
        pour=cfg.task_tools.tools["pour_water_into_cup"].enabled,
    )


def jpeg(rgb):
    buf = io.BytesIO()
    Image.fromarray(rgb).save(buf, format="JPEG", quality=78)
    return base64.b64encode(buf.getvalue()).decode("ascii")


@web.middleware
async def local(request, handler):
    if request.remote not in ("127.0.0.1", "::1"):
        raise web.HTTPForbidden()
    port = request.transport.get_extra_info("sockname")[1]
    if request.host not in (f"localhost:{port}", f"127.0.0.1:{port}"):
        raise web.HTTPForbidden()
    landing = request.path == "/" and request.headers.get("Sec-Fetch-Mode") == "navigate"
    if not landing and request.headers.get("Sec-Fetch-Site") not in (None, "same-origin", "none"):
        raise web.HTTPForbidden()
    if request.method == "POST" and request.headers.get("Origin") != "http://" + request.host:
        raise web.HTTPForbidden()
    response = await handler(request)
    response.headers.update(
        {
            "Cache-Control": "no-store",
            "X-Content-Type-Options": "nosniff",
            "Content-Security-Policy": "default-src 'self'; script-src 'self' 'unsafe-inline'; style-src 'self' 'unsafe-inline'; img-src 'self' data:; media-src 'self' blob:; frame-ancestors 'none'; base-uri 'none'; object-src 'none'",
            "Permissions-Policy": "microphone=(self), camera=()",
        }
    )
    return response


def create_app(data, videos, speech, observe_url=None, run_dir=CACHE.parent):
    app = web.Application(middlewares=[local], client_max_size=200000)

    async def asset(req):
        return web.FileResponse(FILES[req.path])

    async def video(req):
        path = videos[int(req.match_info["i"])]
        if not path:
            raise web.HTTPNotFound()
        return web.FileResponse(path)

    async def bootstrap(req):
        return web.json_response(data)

    async def review(req):
        return web.json_response(await asyncio.to_thread(review_state, run_dir))

    voice_busy = asyncio.Lock()

    async def voice(req):
        asr = req.path.endswith("listen")
        if not (speech.asr if asr else speech.tts):
            raise web.HTTPServiceUnavailable()
        if req.content_type != ("application/octet-stream" if asr else "text/plain"):
            raise web.HTTPUnsupportedMediaType()
        if voice_busy.locked():
            raise web.HTTPTooManyRequests()
        try:
            payload = await req.read()
            async with voice_busy:
                if asr:
                    result = await asyncio.to_thread(speech.recognize, payload)
                    return web.json_response({"text": result})
                audio = await asyncio.to_thread(speech.synthesize, payload.decode())
                return web.Response(body=audio, content_type="audio/wav")
        except ValueError:
            raise web.HTTPBadRequest() from None

    for path in FILES:
        app.router.add_get(path, asset)
    app.router.add_get("/api/data", bootstrap)
    app.router.add_get("/api/review", review)
    app.router.add_get("/video/{i:[012]}", video)
    app.router.add_post("/api/listen", voice)
    app.router.add_post("/api/speak", voice)
    if observe_url:
        observer = RollioObserver(observe_url)

        async def subscribe(_):
            async with observer:
                yield

        app.cleanup_ctx.append(subscribe)

        async def snapshot(req):
            try:
                obs = await observer.read()
            except RuntimeError:
                raise web.HTTPServiceUnavailable(text="No fresh snapshot") from None
            frames = await asyncio.to_thread(lambda: [jpeg(rgb) for rgb in obs.images])
            if observer.fault or not 0 <= time.time() - obs.ts <= 0.25:
                raise web.HTTPServiceUnavailable(text="Expired snapshot")
            return web.json_response(
                dict(ts=obs.ts, state=list(map(float, obs.state)), images=frames)
            )

        app.router.add_get("/api/snapshot", snapshot)
    return app


def serve(cfg, args):
    from ..cli import rehearse

    if not 1024 <= args.port <= 65535:
        raise ValueError("Invalid dashboard port")
    if not all(p.is_file() for p in FILES.values()):
        raise ValueError("Run npm ci --prefix rollio_harness/dashboard first")
    root = ensure_rollio_root()
    if args.observe:
        check_url(args.rollio_url, ("ws", "wss"))
    source = args.dataset or root / "output/书本和杯子归位"
    record, videos = (
        episode(source, args.episode, CACHE)
        if args.dataset or source.is_dir()
        else (None, [None] * 3)
    )
    voice = Speech(args.voice_dir)
    voice.load()
    simulation = asyncio.run(rehearse(cfg, False))
    data = dict(
        episode=record,
        joints=joints(root),
        runs=diagnostics(root),
        config=public_config(cfg),
        simulate=dict(status=simulation.status, calls=simulation.calls),
        observe=args.observe,
        asr=bool(voice.asr),
        tts=bool(voice.tts),
        phrases=[s.replace(" ", "") for s in PHRASES],
    )
    app = create_app(data, videos, voice, args.rollio_url if args.observe else None, args.run_dir)
    web.run_app(app, host="127.0.0.1", port=args.port, access_log=None)
