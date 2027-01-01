#!/usr/bin/env python3
"""원본 노드를 바꾸지 않고, 실행 시점에 함수를 감싸 사건을 JSONL로 남기며 실행한다.

사용법: traced_node.py <coordinator|monitor|fake_nav|fake_perc> --ros-args ...
환경변수 TRACE_EVENTS: 사건을 덧붙일 파일. 시각은 CLOCK_MONOTONIC이라 프로세스 간 비교가 된다.
"""

import functools  # 감싼 함수의 이름을 유지한다.
import json  # 사건을 한 줄로 저장한다.
import os  # 환경변수와 PID를 읽는다.
import sys  # 인자와 종료 코드를 다룬다.
import time  # 단조 시계를 읽는다.

SINK = open(os.environ['TRACE_EVENTS'], 'a', buffering=1)  # 줄 단위로 바로 쓴다.


# 기능: 사건 한 건을 기록한다. 입력: 종류와 내용. 출력: 없음.
def emit(kind, **data):
    SINK.write(json.dumps({'t': time.monotonic(), 'pid': os.getpid(), 'kind': kind, **data},
                          ensure_ascii=False, default=str) + '\n')


# 기능: 메서드를 감싼다. before/after는 원래 동작을 바꾸지 않고 기록만 한다.
def wrap(cls, name, before=None, after=None):
    original = getattr(cls, name)

    # 기능: 원본 함수를 호출하고 사건을 기록한다.
    @functools.wraps(original)
    def wrapper(self, *args, **kwargs):
        state = before(self, *args, **kwargs) if before else None
        result = original(self, *args, **kwargs)
        if after:
            after(self, state, result, *args, **kwargs)
        return result

    setattr(cls, name, wrapper)


# 기능: 관제 내부 상태를 읽어 잔류 데이터 판정에 쓴다.
def snapshot(node):
    with node._lock:
        clients = [*node.nav_ctrl_cli.values(), *node.perc_mode_cli.values()]
        emit(
            'snapshot', state=node.state, fc=node.fc_stage, mission=node.mission_id,
            pending_goals=len(node._pending_goals), stop_batch=node._stop_batch is not None,
            return_job=node._return_job is not None, handover=node._handover is not None,
            candidate=node.pending_candidate is not None, spot=node._spot is not None,
            rejected=len(node.rejected_points), stop_unconfirmed=node._stop_unconfirmed,
            route_tokens=sum(t is not None for t in node._route_tokens.values()),
            goal_handles=len(node.recovery.goal_handles),
            service_pending=sum(len(c._pending_requests) for c in clients),
            action_pending=sum(len(c._pending_goal_requests) + len(c._pending_result_requests)
                               + len(c._pending_cancel_requests) for c in node.route_cli.values()),
            timers=len(list(node.timers)),
        )


# 기능: 관제 함수에 기록을 덧씌운다.
def trace_coordinator():
    from trace_coordinator import coordinator_node as mod
    cls = mod.TraceCoordinatorNode
    last = {}

    # 기능: 발행한 UI 상태를 기록한다.
    def ui(self, _state, _result, *a):  # 화면 상태가 달라질 때만 기록한다.
        now = (self.state, self.fc_stage, self.mission_id, self.status_message, self.mission_result)
        if now != last.get('ui'):
            last['ui'] = now
            emit('ui', state=now[0], fc=now[1], mission=now[2], status=now[3], result=now[4],
                 search_expanded=getattr(self, 'search_expanded', False),
                 verified=list(getattr(self, 'verified_zones', [])))

    wrap(cls, '_publish_ui_state_locked', after=ui)
    wrap(cls, '_call_nav_control',
         before=lambda self, robot, command, reason, **kw: emit(
             'nav_send', robot=robot, command=int(command), reason=reason,
             stop_batch=id(kw.get('batch')) if kw.get('batch') else None))
    wrap(cls, '_on_stop_reply',
         before=lambda self, batch, robot, error: emit(
             'stop_reply', robot=robot, error=error, batch=id(batch),
             current=batch is self._stop_batch))
    wrap(cls, '_complete_stop_locked',
         before=lambda self, batch: emit(
             'stop_complete', batch=id(batch), replies=dict(batch.replies),
             pending_goals=len(self._pending_goals)))
    wrap(cls, '_send_route_goal_locked',
         before=lambda self, robot, mission, task, waypoints, zones: emit(
             'goal_request', robot=robot, mission=mission, task=int(task), zones=list(zones),
             state=self.state, stop_batch=self._stop_batch is not None,
             current_mission=self.mission_id),
         after=lambda self, _s, result, robot, mission, task, *a: emit(
             'goal_request_done', robot=robot, task=int(task), sent=result is not None))
    wrap(cls, '_send_return_goal_locked',
         before=lambda self: emit(
             'return_goal', robot=self._return_job.robots[0], stop_batch=self._stop_batch is not None))
    wrap(cls, '_on_detection',
         before=lambda self, robot, msg: (self.state, self.pending_candidate),
         after=lambda self, before, _r, robot, msg: emit(
             'detection', robot=robot, candidate=msg.candidate_id, mission=msg.mission_id,
             mode=int(msg.mode), state_before=before[0], state_after=self.state,
             accepted=self.pending_candidate is msg and before[1] is not msg,
             x=msg.object_pose.x, y=msg.object_pose.y))
    wrap(cls, '_record_fault_event_locked',
         before=lambda self, event, detail='': emit('fault', event=event, detail=detail))
    for name in ('_srv_submit', '_srv_confirm_candidate', '_srv_confirm_departure',
                 '_srv_control_mission'):
        wrap(cls, name,
             before=lambda self, req, res, name=name: emit('srv_begin', name=name, state=self.state),
             after=lambda self, _s, result, req, res, name=name: emit(
                 'srv_end', name=name, state=self.state, mission=self.mission_id,
                 ok=next((getattr(result, k) for k in ('accepted', 'processed', 'success', 'started')
                          if hasattr(result, k)), None),
                 message=getattr(result, 'message', '')))
    init = cls.__init__

    # 기능: 경로 전송을 기록한다.
    def start(self, *a, **kw):
        init(self, *a, **kw)
        from rclpy.clock import Clock, ClockType
        self.create_timer(0.25, lambda: snapshot(self), clock=Clock(clock_type=ClockType.STEADY_TIME))

    cls.__init__ = start
    return mod.main


# 기능: Monitor 발행에 기록을 덧씌운다.
def trace_monitor():
    from trace_monitor import health_monitor_node as mod
    return mod.main


# 기능: 가짜 주행에 기록을 덧씌운다.
def trace_fake_nav():
    from trace_fakes import fake_navigation_node as mod
    cls = mod.FakeNavigationNode
    wrap(cls, '_on_goal',
         after=lambda self, _s, response, goal: emit(
             'nav_goal', robot=self._robot_id, accepted=int(response.value) == 2,
             task=int(goal.task_type), mission=goal.mission_id, zones=list(goal.zone_ids)))
    wrap(cls, '_on_nav_control',
         before=lambda self, req, res: emit(
             'nav_recv', robot=self._robot_id, command=int(req.command), state=self._route.get_state()),
         after=lambda self, _s, result, req, res: emit(
             'nav_done', robot=self._robot_id, command=int(req.command), ok=result.success))
    wrap(mod.FakeRouteExecutor, 'execute',
         before=lambda self, handle: emit('route_start', robot=self._node._robot_id,
                                          task=int(handle.request.task_type)),
         after=lambda self, _s, result, handle: emit(
             'route_end', robot=self._node._robot_id, task=int(handle.request.task_type),
             status=int(result.status)))
    return mod.main


# 기능: 가짜 비전에 기록을 덧씌운다.
def trace_fake_perc():
    from trace_fakes import fake_perception_node as mod
    cls = mod.FakePerceptionNode
    wrap(cls, '_on_set_mode',
         before=lambda self, req, res: emit(
             'perc_mode', robot=self._robot_id, mode=int(req.mode), mission=req.mission_id,
             zones=list(req.active_zones), rejected=len(req.rejected_points),
             prompts=list(req.text_prompts)))
    return mod.main


if __name__ == '__main__':
    role = sys.argv.pop(1)
    import faulthandler, signal  # SIGUSR1을 받으면 모든 스레드의 위치를 표준 오류에 남긴다.
    faulthandler.register(signal.SIGUSR1, all_threads=True)
    entry = {'coordinator': trace_coordinator, 'monitor': trace_monitor,
             'fake_nav': trace_fake_nav, 'fake_perc': trace_fake_perc}[role]()
    if os.environ.get('TRACE_PLAIN'):  # 계측 부하 비교용: 감싸지 않은 원본 함수로 실행한다.
        import importlib
        from trace_coordinator import coordinator_node
        importlib.reload(coordinator_node)
        entry = coordinator_node.main if role == 'coordinator' else entry
    emit('process_start', role=role)
    sys.exit(entry(None))
