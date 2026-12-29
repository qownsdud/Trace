"""단일 프로세스 REST/WS 게이트웨이. 모의 상태 전이는 mock.py에만 둔다."""
import asyncio
import io
import json
import os
from contextlib import asynccontextmanager
from typing import Annotated, Literal
from uuid import UUID

import yaml
from fastapi import FastAPI, Request, WebSocket, HTTPException
from fastapi.exceptions import RequestValidationError
from fastapi.responses import JSONResponse, Response
import mimetypes
from PIL import Image
from pydantic import BaseModel, ConfigDict, Field, StringConstraints

from .mock import MockBridge
from .store import Store, ROOT, now

UI = ROOT.parent / 'frontend'
BRINGUP = ROOT.parent.parent / 'trace_bringup'
Lang = Literal['ko','en','zh','ja','fr','es']
Text = Annotated[str, StringConstraints(strip_whitespace=True, min_length=1, max_length=100)]
Photo = Annotated[str, Field(max_length=14000000)]


# 알 수 없는 필드와 무한대 좌표를 거부한다.
class Body(BaseModel):
    model_config = ConfigDict(extra='forbid', str_strip_whitespace=True, allow_inf_nan=False)


class Query(Body):
    query_text: str = Field(min_length=1, max_length=50)


class Start(Query):
    search_prompt: str = Field('', max_length=100)
    user_wait_zone_id: Text
    locale: Lang = 'ko'
    lost_place: Text = '미상'
    lost_at: Text | None = None
    contact: str = Field('', pattern=r'^$|^\+[1-9][0-9]{7,14}$')


class Decision(Body):
    mission_id: UUID
    decision: Literal['ACCEPT','REJECT']
    staff_approved: bool = False


class Control(Body):
    command: Literal['CONFIRM_DEPARTURE','STAFF_APPROVE','RESUME','ABORT','CLOSE']


class Item(Body):
    description: Text
    found_place: Text
    found_at: Text | None = None
    staff_team: Text
    pickup_place: Text
    photo: Photo = ''


class Pose(Body):
    x: float
    y: float
    theta: float = 0


class Event(Body):
    kind: Literal['detect','progress','arrive','handoff','fault','recover','not_found']
    robot_ns: Literal['robot1','robot2'] = 'robot1'
    zone_id: str = Field('', max_length=50)
    class_name: str | None = Field(None, min_length=1, max_length=70)
    color: str = Field('', max_length=24)
    map_pose: Pose | None = None
    score: float = Field(0.95, ge=0, le=1)
    bbox: tuple[int,int,int,int] = (0,0,560,280)
    photo: Photo = ''
    error_code: Literal['ERR_COMM_LOST','ERR_LOCALIZATION_LOST','ERR_DETECTOR_FAILURE','ERR_PATH_BLOCKED'] = 'ERR_COMM_LOST'


# 동일 PC의 브라우저만 시연 서버에 접근한다.
def local(req):
    host = req.headers.get('host','')
    return (req.client and req.client.host in ('127.0.0.1','::1') and
            host.split(':')[0] in ('localhost','127.0.0.1') and
            req.headers.get('origin') in (None, 'http://' + host))


# 실제 ROS 연동 시 factory에서 상태 구독 콜백과 비동기 서비스 어댑터를 연결한다.
def create_app(root=None, factory=MockBridge, timeout=3):
    if os.getenv('TRACE_MODE','mock') != 'mock' and factory is MockBridge:
        raise RuntimeError('ROS bridge is not installed')
    config = yaml.safe_load((BRINGUP/'config/trace_params.yaml').read_text())
    common = config['trace_common']['ros__parameters']
    zones = yaml.safe_load((BRINGUP/'config'/common['zones_file']).read_text())
    meta = yaml.safe_load((BRINGUP/'maps/map.yaml').read_text())
    listeners = set()
    latest = None

    # 느린 연결에는 과거 프레임 대신 최신 상태 하나만 대기시킨다.
    def publish(status):
        nonlocal latest
        latest = json.dumps(status, ensure_ascii=False)
        for queue in listeners:
            if queue.full():
                queue.get_nowait()
            queue.put_nowait(latest)

    @asynccontextmanager
    async def lifespan(app):
        store = app.state.store = Store(root or ROOT.parent/'.runtime')
        try:
            bridge = app.state.bridge = factory(store, zones, config, publish)
            publish(bridge.s)
            yield
        finally:
            store.db.close()

    app = FastAPI(lifespan=lifespan)
    # 작은 시연용 자산만 시작 시 읽고 허용된 파일명으로 제공한다.
    assets = {p.name:p.read_bytes() for p in UI.iterdir() if p.suffix in ('.html','.js','.css')}

    @app.get('/static/{name}')
    async def static(name: str):
        if name not in assets or name.endswith('.html'):
            raise HTTPException(404)
        return Response(assets[name], media_type=mimetypes.guess_type(name)[0])

    @app.middleware('http')
    async def protect(request: Request, call_next):
        if not local(request):
            return Response(status_code=403)
        if int(request.headers.get('content-length','0')) > 14100000:
            return Response(status_code=413)
        with app.state.store.db as db:
            db.execute('DELETE FROM report_contacts WHERE expires_at<=?', (now().isoformat(),))
        response = await call_next(request)
        response.headers['Cache-Control'] = 'no-store'
        return response

    # 잘못된 연락처나 이미지 원문을 오류 응답에 포함하지 않는다.
    @app.exception_handler(RequestValidationError)
    async def invalid(request, exc):
        return JSONResponse(dict(accepted=False,message='Invalid request'), status_code=422)

    @app.exception_handler(ValueError)
    async def rejected(request, exc):
        return JSONResponse(dict(accepted=False,message='Invalid input or mission state'), status_code=400)

    async def invoke(service, body, **extra):
        try:
            data = dict(body.model_dump(mode='json'), **extra)
            result = await asyncio.wait_for(app.state.bridge.call(service, data), timeout)
            return dict(accepted=True, message='OK', **result)
        except TimeoutError:
            return JSONResponse(dict(accepted=False,message='Service timeout'), status_code=504)

    @app.get('/')
    @app.get('/user')
    @app.get('/staff')
    @app.get('/dev')
    async def page(request: Request, lang: Lang = 'ko'):
        if request.url.path == '/dev':
            if factory is not MockBridge:
                raise HTTPException(404)
            return Response(assets['dev.html'], media_type='text/html')
        if request.url.path == '/staff' and lang != 'ko':
            lang = 'en'
        return Response(assets[f'{lang}.html'], media_type='text/html')

    @app.get('/api/zones')
    async def zone_info():
        return zones

    @app.get('/api/map')
    async def map_info():
        return dict(resolution=meta['resolution'], origin=meta['origin'])

    @app.get('/map.png')
    async def map_png():
        out = io.BytesIO()
        with Image.open(BRINGUP/'maps'/meta['image']) as image:
            image.save(out, 'PNG')
        return Response(out.getvalue(), media_type='image/png')

    @app.post('/api/prompts/normalize')
    async def normalize(body: Query):
        return await invoke('normalize_prompt', body)

    @app.post('/api/missions')
    async def start(body: Start):
        return await invoke('start_mission', body)

    @app.post('/api/candidates/{candidate_id}/decision')
    async def decide(candidate_id: UUID, body: Decision):
        return await invoke('submit_decision', body, candidate_id=str(candidate_id))

    @app.post('/api/missions/{mission_id}/control')
    async def control(mission_id: UUID, body: Control):
        return await invoke('control_mission', body, mission_id=str(mission_id))

    @app.post('/api/mock/events')
    async def simulate(body: Event):
        if factory is not MockBridge:
            raise HTTPException(404)
        x,y,right,bottom = body.bbox
        if not (0 <= x < right and 0 <= y < bottom):
            raise ValueError
        return await invoke('event', body)

    @app.get('/api/items')
    async def items(lang: Lang = 'ko'):
        return app.state.store.items(lang)

    @app.post('/api/items')
    async def register(body: Item):
        return await invoke('register_item', body)

    @app.get('/api/classes')
    async def classes(lang: Lang = 'ko'):
        return [dict(r) for r in app.state.store.db.execute("""
            SELECT english_name,translated_name FROM item_classes JOIN class_translations USING(class_key)
            WHERE language_code=? AND is_lost_item=1 ORDER BY random()""", (lang,))]

    # DB에서 정확히 일치하는 URI만 제공한다. 파일 경로 입력은 받지 않는다.
    @app.get('/snapshots/{owner}/{image_id}.jpg')
    async def snapshot(owner: UUID, image_id: UUID):
        row = app.state.store.db.execute('SELECT jpeg FROM photos WHERE uri=?',
                                         (f'/snapshots/{owner}/{image_id}.jpg',)).fetchone()
        if not row:
            raise HTTPException(404)
        return Response(row[0], media_type='image/jpeg')

    # 연결이 끊긴 경우 대기 중인 송신 작업까지 종료한다.
    @app.websocket('/ws/status')
    async def stream(ws: WebSocket):
        if not local(ws):
            return await ws.close(code=1008)
        await ws.accept()
        queue = asyncio.Queue(1)
        listeners.add(queue)
        queue.put_nowait(latest)

        async def send():
            while True:
                await ws.send_text(await queue.get())

        task = asyncio.create_task(send())
        try:
            while (await ws.receive())['type'] != 'websocket.disconnect':
                pass
        finally:
            listeners.discard(queue)
            task.cancel()
            await asyncio.gather(task, return_exceptions=True)

    return app


app = create_app()
