"""포트와 ROS 없이 HTTP/WS ASGI 경계부터 임시 SQLite까지 검증한다."""
import asyncio
import json
import tempfile
import unittest
from urllib.parse import urlsplit
from uuid import uuid4

from backend.app import create_app

START = dict(query_text='검은색 몽블랑 지갑', user_wait_zone_id='wait_desk')
BASE = dict(asgi={'version':'3.0','spec_version':'2.4'}, http_version='1.1',
            client=('127.0.0.1',12000), server=('localhost',8000),
            headers=[(b'host', b'localhost:8000'), (b'content-type', b'application/json')])


class Gateway(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = tmp.name
        await self.open()

    # 실제 파일을 이용해 서버 재실행을 재현한다.
    async def open(self):
        self.app = create_app(self.root, timeout=.2)
        self.life = self.app.router.lifespan_context(self.app)
        await self.life.__aenter__()
        self.bridge = self.app.state.bridge
        self.db = self.app.state.store.db

    async def asyncTearDown(self):
        self.assertFalse(self.db.execute('PRAGMA foreign_key_check').fetchall())
        await self.life.__aexit__(None,None,None)

    async def http(self, url, data=None, code=200):
        path = urlsplit(url)
        scope = dict(BASE, type='http', scheme='http', method='GET' if data is None else 'POST',
                     path=path.path, query_string=path.query.encode())
        out = []
        queue = asyncio.Queue()
        queue.put_nowait(dict(type='http.request', body=json.dumps(data).encode()))
        async def send(message):
            out.append(message)
        await asyncio.wait_for(self.app(scope,queue.get,send), 3)
        buf = b''.join(m.get('body',b'') for m in out)
        self.assertEqual(out[0]['status'],code,(url,buf[:120]))
        if b'application/json' in dict(out[0]['headers']).get(b'content-type',b''):
            return json.loads(buf)
        return buf

    # 실제 WebSocket 경로의 초기 상태와 갱신 메시지를 수집한다.
    async def connect(self):
        q, out = asyncio.Queue(), asyncio.Queue()
        q.put_nowait(dict(type='websocket.connect'))
        task = asyncio.create_task(self.app(dict(BASE,type='websocket',scheme='ws',path='/ws/status',
                                               query_string=b''), q.get, out.put))
        async def close():
            q.put_nowait(dict(type='websocket.disconnect',code=1000))
            await asyncio.wait_for(task,1)
        self.addAsyncCleanup(close)
        self.assertEqual((await asyncio.wait_for(out.get(),1))['type'],'websocket.accept')
        async def receive():
            return json.loads((await asyncio.wait_for(out.get(),1))['text'])
        return receive

    async def event(self, kind, **extra):
        return await self.http('/api/mock/events',dict(kind=kind,**extra))

    async def control(self, command, code=200):
        await self.http('/api/missions/'+self.bridge.s['mission_id']+'/control',dict(command=command),code)

    async def test_robot(self):
        read = await self.connect()
        self.assertEqual((await read())['mission_state'],'IDLE')
        self.bridge.config['require_staff_approval'] = True
        mid = (await self.http('/api/missions',START))['mission_id']
        self.assertEqual((await read())['mission_state'],'SEARCHING')
        await self.event('progress')
        await self.event('detect', robot_ns='robot2',class_name='long wallet',color='black')
        state = await (await self.connect())()
        c = state['active_candidate']
        self.assertTrue((await self.http(c['image_uri'])).startswith(b'\xff\xd8'))
        await self.http('/snapshots/'+mid+'/'+str(uuid4())+'.jpg',code=404)
        url = '/api/candidates/'+c['candidate_id']+'/decision'
        decision = dict(mission_id=mid,decision='ACCEPT')
        await self.http(url,dict(decision,mission_id=str(uuid4())),400)
        await self.http(url,decision)
        await self.http(url,decision,400)
        await self.control('STAFF_APPROVE')
        self.assertEqual(self.bridge.s['guide_robot'],'robot1')
        await self.control('CONFIRM_DEPARTURE',400)
        await self.event('arrive')
        await self.control('CONFIRM_DEPARTURE')
        await self.event('handoff')
        self.assertEqual(self.bridge.s['mission_state'],'ARRIVED_HANDOFF')
        await self.control('CLOSE')
        self.assertEqual(self.bridge.s['mission_state'],'IDLE')

    async def test_persist(self):
        item=dict(description='검은색 장지갑',found_place='A',staff_team='B',pickup_place='C')
        await self.http('/api/items',item)
        await self.http('/api/items',dict(item,photo='invalid'),400)
        await self.http('/api/missions',dict(START,contact='+12025550123'))
        await self.life.__aexit__(None,None,None)
        await self.open()
        s = self.bridge.s
        self.assertEqual(s['mission_state'],'WAITING_USER_CONFIRM')
        self.assertNotIn('12025550123',json.dumps(s))
        self.assertNotIn('12025550123',self.db.execute('SELECT contact_ref FROM report_contacts').fetchone()[0])
        self.assertEqual(len(await self.http('/api/items')),1)
        await self.http('/api/candidates/'+s['active_candidate']['candidate_id']+'/decision',
                        dict(mission_id=s['mission_id'],decision='REJECT'))
        self.assertEqual(s['mission_state'],'SEARCHING')
        await self.event('not_found')
        await self.control('CLOSE')

    async def test_fault(self):
        await self.http('/api/missions',START)
        await self.http('/api/missions',START,400)
        await self.event('fault')
        await self.control('RESUME',400)
        await self.event('recover')
        await self.control('RESUME')
        await self.control('ABORT')
        await self.control('CLOSE')

    async def test_pages_and_mapping(self):
        for lang in ['ko','en','zh','ja','es','fr']:
            self.assertIn(b'id=req',await self.http('/user?lang='+lang))
            self.assertEqual(len(await self.http('/api/classes?lang='+lang)),21)
        for url in ['/staff','/dev','/map.png','/api/map','/api/zones','/static/ui.js']:
            self.assertTrue(await self.http(url))
        for text in ['財布','钱包','지갑','wallet','portefeuille','cartera']:
            res=await self.http('/api/prompts/normalize',dict(query_text=text))
            self.assertEqual(res['normalized_prompt'],'wallet .')
        await self.event('detect',class_name='wallet',color='red')
        await self.event('detect',class_name='unknown_label')
        await self.http('/api/missions',START)
        self.assertEqual(self.bridge.s['mission_state'],'SEARCHING')
        self.assertEqual((await self.http('/api/items'))[1]['translated_name'],'지갑')

    async def test_invalid(self):
        for query,code in [('!!야',400),('a'*51,422),('chair',400)]:
            await self.http('/api/missions',dict(START,query_text=query),code)
        await self.http('/api/missions',dict(START,user_wait_zone_id='bad'),400)
        await self.http('/api/missions',dict(START,contact='bad'),422)
        await self.http('/api/missions/not-id/control',dict(command='CLOSE'),422)
        self.assertEqual(self.db.execute('SELECT count(*) FROM reports').fetchone()[0],0)

    async def test_timeout(self):
        async def slow(*args):
            await asyncio.sleep(2)
        self.bridge.call = slow
        await self.http('/api/missions',START,504)

    async def test_rejected_radius(self):
        await self.http('/api/missions',START)
        await self.event('detect',class_name='wallet')
        s = self.bridge.s
        await self.http('/api/candidates/'+s['active_candidate']['candidate_id']+'/decision',
                        dict(mission_id=s['mission_id'],decision='REJECT'))
        await self.event('detect',class_name='wallet')
        self.assertEqual(s['mission_state'],'SEARCHING')
        await self.event('progress')
        await self.event('detect',class_name='wallet')
        self.assertEqual(s['mission_state'],'WAITING_USER_CONFIRM')

    async def test_late_staff(self):
        await self.http('/api/missions',dict(START,query_text='검은 가방',search_prompt='black bag .'))
        await self.http('/api/items',dict(description='black backpack',found_place='A',staff_team='B',pickup_place='C'))
        s = self.bridge.s
        await self.http('/api/candidates/'+s['active_candidate']['candidate_id']+'/decision',
                        dict(mission_id=s['mission_id'],decision='ACCEPT'))
        self.assertEqual(s['mission_state'],'ARRIVED_HANDOFF')
        self.assertEqual(s['active_candidate']['pickup_place'],'C')
