"""관제 PC에서는 이 클래스 대신 ROS 서비스 호출과 상태 구독을 구현한다."""
import json
import math
import time

from .store import uid, now, color

TERMINAL = ('ARRIVED_HANDOFF', 'NOT_FOUND', 'ABORTED')


# ROS 시간 형식으로 변환한다.
def stamp():
    sec, nanosec = divmod(time.time_ns(), 10**9)
    return dict(sec=sec, nanosec=nanosec)


def pose(p):
    return dict(x=p['x'], y=p['y'], theta=p.get('yaw', 0))


class MockBridge:
    # Coordinator의 상태를 복원한다. 화면에서는 전이 규칙을 실행하지 않는다.
    def __init__(self, store, zones, config, publish):
        self.store, self.db, self.publish = store, store.db, publish
        self.config = config['trace_coordinator_node']['ros__parameters'].copy()
        self.radius = config['trace_perception_node']['ros__parameters']['reject_suppress_radius_m']
        self.names = config['trace_common']['ros__parameters']['robot_namespaces']
        self.zones = {z['zone_id']: z for z in zones['zones']}
        self.wait = {z['zone_id']: z for z in zones['user_wait_zones']}
        self.reset()
        saved = self.db.execute('SELECT payload FROM mock_state').fetchone()
        if saved:
            self.s = json.loads(saved[0])

    # 새 미션을 위한 초기 상태를 만든다.
    def reset(self):
        robots, health = [], []
        for name, zone in zip(self.names, self.zones.values()):
            points = zone['search_waypoints']
            robots.append(dict(robot_ns=name, robot_state='R_IDLE', current_zone_id=zone['zone_id'],
                               map_pose=pose(points[0]), progress_idx=0, progress_total=len(points), error_code=''))
            health.append(dict(stamp=stamp(), robot_ns=name, comm_ok=True, loc_ok=True, camera_ok=True,
                               error_code='', last_seen_sec=0.0))
        self.s = dict(stamp=stamp(), mission_id='', mission_state='IDLE', query_text='', search_prompt='',
                      guard_robot='', guide_robot='', awaiting_staff_approval=False, awaiting_departure_confirm=False,
                      candidate_decision_status='', active_candidate=None, robot_statuses=robots,
                      active_error_code='', active_message='', system_health=health, user_wait_zone_id='')

    # 최신 상태를 동일 트랜잭션에 기록한다.
    def save(self):
        s = self.s
        s['stamp'] = stamp()
        for row in s['system_health']:
            if row['comm_ok']:
                row['stamp'] = s['stamp']
        self.db.execute('INSERT OR REPLACE INTO mock_state VALUES(1,?)', (json.dumps(s),))
        self.db.execute('UPDATE missions SET state=?,guard_robot=?,guide_robot=?,updated_at=? WHERE mission_id=?',
                        (s['mission_state'], s['guard_robot'] or None, s['guide_robot'] or None,
                         now().isoformat(), s['mission_id']))

    # 호출 실패 시 메모리와 SQLite를 함께 이전 상태로 되돌린다.
    async def call(self, service, data):
        if service == 'normalize_prompt':
            return dict(normalized_prompt=self.store.normalize(data['query_text']))
        old = json.dumps(self.s)
        try:
            with self.db:
                result = getattr(self, service)(data)
                self.save()
        except Exception:
            self.s = json.loads(old)
            raise
        self.publish(self.s)
        return result or {}

    # 탐색 도중 직원이 추가한 물품도 같은 후보 검사에 포함한다.
    def register_item(self, data):
        iid = self.store.item(data)
        if self.s['mission_state'] == 'SEARCHING':
            self.search()
        return dict(item_id=iid)

    # 미션 시작과 동시에 기존 DB의 후보부터 검사한다.
    def start_mission(self, d):
        if self.s['mission_state'] != 'IDLE' or d['user_wait_zone_id'] not in self.wait:
            raise ValueError('Busy or invalid wait zone')
        prompt = self.store.normalize(d['query_text'])
        if d['search_prompt'] and d['search_prompt'] != prompt:
            raise ValueError('Prompt mismatch')
        mid, rid = uid(), self.store.report(d)
        self.db.execute("INSERT INTO missions VALUES(?,?,?,?,'SEARCHING',NULL,NULL,?)",
                        (mid, rid, prompt, d['user_wait_zone_id'], now().isoformat()))
        self.s.update(mission_id=mid, query_text=d['query_text'], search_prompt=prompt,
                      user_wait_zone_id=d['user_wait_zone_id'])
        self.search()
        return dict(mission_id=mid, report_id=rid)

    # 세부 종류나 색이 양쪽에서 명시적으로 충돌할 때만 제외한다.
    def search(self):
        s = self.s
        s.update(mission_state='SEARCHING', active_candidate=None, active_message='')
        for r in s['robot_statuses']:
            r['robot_state'] = 'R_SEARCHING'
        query = self.store.classify(s['query_text'])
        shade = color(s['query_text'])
        rejected = self.db.execute("SELECT map_x,map_y FROM candidates WHERE mission_id=? AND status='REJECTED' AND robot_ns IS NOT NULL",
                                   (s['mission_id'],)).fetchall()
        for item in self.store.items('ko'):
            if item['robot'] and any(math.hypot(item['x']-x, item['y']-y) <= self.radius for x,y in rejected):
                continue
            keys = {query['class_key'], item['class_key']}
            generic = 'bag' in keys and query['category'] == item['category'] == 'bag'
            if not generic and len(keys) > 1 and keys not in (
                    {'wallet','long_wallet'}, {'earbuds','wireless_earbuds'}):
                continue
            if shade and color(item['description']) not in ('', shade):
                continue
            if self.db.execute("""SELECT 1 FROM candidates c JOIN missions m USING(mission_id)
                WHERE item_id=? AND (mission_id=? OR (status='ACCEPTED' AND state='ARRIVED_HANDOFF'))""",
                               (item['item_id'], s['mission_id'])).fetchone():
                continue
            self.offer(item)
            break

    # 한 번 노출된 후보에는 고유 ID를 부여한다.
    def offer(self, item):
        s = self.s
        cid, mid, robot = uid(), s['mission_id'], item['robot']
        self.db.execute("""INSERT INTO candidates(candidate_id,mission_id,item_id,robot_ns,zone_id,
            map_x,map_y,map_theta,bbox_json,score,image_uri) VALUES(?,?,?,?,?,?,?,?,?,?,?)""",
            (cid, mid, item['item_id'], robot, item['zone'], item['x'], item['y'], item['theta'],
             item['bbox'], item['score'], item['photo_uri']))
        event = dict(stamp=stamp(), event_type=0, mission_id=mid, candidate_id=cid, robot_ns=robot or '',
                     zone_id=item['zone'] or '', map_pose={k:item[k] for k in ('x','y','theta')} if robot else None,
                     bbox=json.loads(item['bbox'] or '[]'), score=item['score'], image_uri=item['photo_uri'] or '',
                     error_code='', message=item['description'], pickup_place=item['pickup_place'] or '',
                     found_place=item['found_place'])
        s.update(mission_state='WAITING_USER_CONFIRM', candidate_decision_status='PENDING', active_candidate=event)
        for r in s['robot_statuses']:
            r['robot_state'] = 'R_HOLD_CANDIDATE' if r['robot_ns'] == robot else 'R_STOPPED'

    # 수락 여부와 직원 승인 여부를 분리한다.
    def submit_decision(self, d):
        s, c = self.s, self.s['active_candidate']
        if (not c or s['mission_state'] != 'WAITING_USER_CONFIRM' or d['mission_id'] != s['mission_id']
                or d['candidate_id'] != c['candidate_id'] or s['candidate_decision_status'] != 'PENDING'
                or d['staff_approved']):
            raise ValueError('Invalid or stale decision')
        status = d['decision'] + 'ED'
        self.db.execute('UPDATE candidates SET status=?,decided_at=? WHERE candidate_id=?',
                        (status, now().isoformat(), c['candidate_id']))
        s['candidate_decision_status'] = status
        if status == 'REJECTED':
            self.search()
        elif self.config['require_staff_approval']:
            s['awaiting_staff_approval'] = True
        else:
            self.assign()

    # 직원 보관 물품은 이동 없이 수령처를 안내한다.
    def assign(self):
        s = self.s
        s['awaiting_staff_approval'] = False
        guard = s['active_candidate']['robot_ns']
        if not guard:
            self.finish('ARRIVED_HANDOFF')
            return
        guide = next(n for n in self.names if n != guard)
        s.update(mission_state='ROLE_SWITCHING', guard_robot=guard, guide_robot=guide)
        for r in s['robot_statuses']:
            r['robot_state'] = 'R_GUARDING' if r['robot_ns'] == guard else 'R_MOVING_TO_USER'

    def depart(self):
        self.s.update(mission_state='GUIDING_AND_GUARDING', awaiting_departure_confirm=False)
        self.robot(self.s['guide_robot'])['robot_state'] = 'R_GUIDING_USER'

    def robot(self, name):
        return self.s['robot_statuses'][self.names.index(name)]

    def finish(self, state):
        self.s.update(mission_state=state, awaiting_departure_confirm=False, awaiting_staff_approval=False)
        for r in self.s['robot_statuses']:
            r['robot_state'] = 'R_STOPPED'

    # 지난 미션의 명령과 중복 명령은 반영하지 않는다.
    def control_mission(self, d):
        s, cmd = self.s, d['command']
        state = s['mission_state']
        if d['mission_id'] != s['mission_id'] or state == 'IDLE':
            raise ValueError('Stale mission')
        if cmd == 'ABORT' and state not in TERMINAL:
            self.finish('ABORTED')
        elif cmd == 'CLOSE' and state in TERMINAL:
            self.reset()
        elif cmd == 'STAFF_APPROVE' and s['awaiting_staff_approval']:
            self.assign()
        elif cmd == 'CONFIRM_DEPARTURE' and s['awaiting_departure_confirm']:
            self.depart()
        elif cmd == 'RESUME' and state == 'PAUSED_FAULT' and not s['active_error_code']:
            if s['candidate_decision_status'] == 'ACCEPTED':
                if s['approval_pending']:
                    s.update(mission_state='WAITING_USER_CONFIRM', awaiting_staff_approval=True)
                else:
                    self.assign()
            elif s['active_candidate']:
                s['mission_state'] = 'WAITING_USER_CONFIRM'
                for r in s['robot_statuses']:
                    if r['robot_ns'] == s['active_candidate']['robot_ns']:
                        r['robot_state'] = 'R_HOLD_CANDIDATE'
            else:
                self.search()
            s.pop('approval_pending', None)
        else:
            raise ValueError('Command unavailable')

    # 개발 화면이 가상의 인식·주행·장애 이벤트를 발생시킨다.
    def event(self, d):
        s, kind = self.s, d['kind']
        state, name = s['mission_state'], d['robot_ns']
        r = self.robot(name)
        if kind == 'detect' and state in ('IDLE', 'SEARCHING') and d['class_name']:
            zone = d['zone_id'] or r['current_zone_id']
            if zone not in self.zones:
                raise ValueError('Unknown zone')
            point = d['map_pose'] or (r['map_pose'] if zone == r['current_zone_id']
                                      else pose(self.zones[zone]['search_waypoints'][0]))
            r.update(map_pose=point, current_zone_id=zone)
            iid = self.store.item(dict(d, found_place=self.zones[zone]['name']), True, s['mission_id'])
            self.db.execute('INSERT INTO observations VALUES(?,?,?,?,?,?,?,?)',
                            (iid, name, zone, point['x'], point['y'], point['theta'], d['score'], json.dumps(d['bbox'])))
            if state == 'SEARCHING':
                self.search()
            return dict(item_id=iid)
        if kind == 'progress' and state == 'SEARCHING':
            pts = self.zones[r['current_zone_id']]['search_waypoints']
            idx = (r['progress_idx'] + 1) % len(pts)
            r.update(progress_idx=idx, map_pose=pose(pts[idx]))
        elif kind == 'arrive' and state == 'ROLE_SWITCHING' and not s['awaiting_departure_confirm']:
            wait = s['user_wait_zone_id']
            self.robot(s['guide_robot']).update(map_pose=pose(self.wait[wait]['pose']), current_zone_id=wait,
                                                robot_state='R_STOPPED')
            if self.config['require_departure_confirm']:
                s['awaiting_departure_confirm'] = True
            else:
                self.depart()
        elif kind == 'handoff' and state == 'GUIDING_AND_GUARDING':
            zone = s['active_candidate']['zone_id']
            self.robot(s['guide_robot']).update(map_pose=pose(self.zones[zone]['safe_arrival_pose']), current_zone_id=zone)
            self.finish('ARRIVED_HANDOFF')
        elif kind == 'not_found' and state == 'SEARCHING':
            s['active_error_code'] = 'ERR_NOT_FOUND'
            self.finish('NOT_FOUND')
        elif kind == 'fault' and state not in (*TERMINAL, 'IDLE', 'PAUSED_FAULT'):
            code = d['error_code']
            s.update(active_error_code=code, approval_pending=s['awaiting_staff_approval'], active_message=code)
            self.finish('PAUSED_FAULT')
            r.update(error_code=code, robot_state='R_COMM_LOST' if code=='ERR_COMM_LOST' else 'R_BLOCKED')
            s['system_health'][self.names.index(name)].update(error_code=code, comm_ok=code!='ERR_COMM_LOST',
                loc_ok=code!='ERR_LOCALIZATION_LOST', camera_ok=code!='ERR_DETECTOR_FAILURE')
        elif kind == 'recover' and state == 'PAUSED_FAULT':
            s.update(active_error_code='', active_message='')
            for robot, health in zip(s['robot_statuses'], s['system_health']):
                robot['error_code'] = ''
                health.update(error_code='', comm_ok=True, loc_ok=True, camera_ok=True)
        else:
            raise ValueError('Event unavailable')
