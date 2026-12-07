"""Deterministic gesture qualification; independent of model and hardware."""
from copy import deepcopy
import math
import time
from uuid import uuid4

DEFAULT_PARAMETERS = dict(tau_ms=150, threshold=.85, confirm_ms=800,
                          min_samples=8, max_gap_ms=250, fresh_ms=1000)


class VisionState:
    def __init__(self, clock=time.monotonic):
        self.clock = clock
        self.parameters = deepcopy(DEFAULT_PARAMETERS)
        self.source = 'CV'
        self.enabled = self.ready = False
        self.session = self.model_id = None
        self.generation = self.state_id = 0
        self.last_seq = self.last_capture = self.received = None
        self.raw = self.smoothed = None
        self.confirmed = self.candidate = self.candidate_since = None
        self.samples = 0
        self.status, self.reason = 'DISABLED', None
        self.open_confirmed = False
        self.closed_since = None

    def reset_filter(self):
        self.smoothed = self.confirmed = self.candidate = self.candidate_since = None
        self.samples = 0
        self.open_confirmed = False

    def connect(self, model):
        if self.session is not None:
            raise ValueError('已有识别会话，请先退出原窗口')
        if not isinstance(model, str) or not 1 <= len(model) <= 128:
            raise ValueError('模型标识无效')
        self.disable('DISCONNECTED', '识别会话变化，需重新启用')
        self.session, self.model_id = uuid4().hex, model
        self.last_seq = self.last_capture = self.received = self.raw = None
        return self.session

    def fresh(self):
        return self.session is not None and self.last_capture is not None and (self.clock()-self.last_capture)*1000 < self.parameters['fresh_ms']

    def enable(self):
        if self.source != 'CV' or not self.fresh():
            raise ValueError('需要 CV 来源及新鲜识别数据')
        self.generation = ((self.generation + 1) & 0xffffffff) or 1
        self.enabled, self.ready = True, False
        self.closed_since = None
        self.reset_filter()
        self.status, self.reason = 'WAITING_OPEN', '先稳定张手，再握拳'

    def disable(self, status='DISABLED', reason=None):
        self.generation = ((self.generation + 1) & 0xffffffff) or 1
        self.enabled = self.ready = False
        self.closed_since = None
        self.reset_filter()
        self.status, self.reason = status, reason

    def disconnect(self, session):
        if session != self.session:
            return False
        self.disable('DISCONNECTED', '识别断开，请重新启用')
        self.session = None
        return True

    def configure(self, values):
        if self.enabled:
            raise ValueError('请先停止 CV 控制再修改参数')
        if not isinstance(values, dict) or set(values)-set(DEFAULT_PARAMETERS):
            raise ValueError('未知稳定参数')
        p = {**self.parameters, **values}
        if any(isinstance(v,bool) or not isinstance(v,(int,float)) or not math.isfinite(v) for v in p.values()):
            raise ValueError('参数须为有限数值')
        if not (10<=p['tau_ms']<=2000 and .5<p['threshold']<=1 and 200<=p['confirm_ms']<=10000
                and type(p['min_samples']) is int and 2<=p['min_samples']<=150
                and 50<=p['max_gap_ms']<=250 and p['max_gap_ms']<p['fresh_ms']<=1000):
            raise ValueError('稳定参数超出支持范围')
        self.parameters = p
        self.reset_filter()

    def ingest(self, item):
        now = self.clock()
        if not isinstance(item,dict) or self.session is None or item.get('session_id')!=self.session or item.get('model_id')!=self.model_id:
            return False
        seq, age, probs = item.get('seq'), item.get('age_ms'), item.get('probabilities')
        number = lambda n: not isinstance(n,bool) and isinstance(n,(int,float)) and math.isfinite(n)
        if (type(seq) is not int or not 0<=seq<=0xffffffff or self.last_seq is not None and seq<=self.last_seq
                or not number(age) or not 0<=age<=250 or not isinstance(probs,dict) or set(probs)!={'open','closed'}
                or not all(number(v) and 0<=v<=1 for v in probs.values()) or abs(sum(probs.values())-1)>.001):
            return False
        captured = now-age/1000
        if self.last_capture is not None and captured<=self.last_capture:
            return False
        gap = None if self.last_capture is None else captured-self.last_capture
        self.last_seq,self.last_capture,self.received = seq,captured,now
        self.raw = dict(probs)
        if self.smoothed is None:
            self.smoothed = dict(probs)
        else:
            alpha = -math.expm1(-gap*1000/self.parameters['tau_ms'])
            self.smoothed = {k:self.smoothed[k]+alpha*(probs[k]-self.smoothed[k]) for k in probs}
        if not self.enabled:
            return True
        candidate = next((k for k,v in self.smoothed.items() if v>=self.parameters['threshold']),None)
        if candidate is None:
            self.candidate = self.candidate_since = None
            self.samples = 0
        elif candidate!=self.candidate or gap is None or gap*1000>self.parameters['max_gap_ms']+1e-7:
            self.candidate,self.candidate_since,self.samples = candidate,captured,1
        else:
            self.samples += 1
        if self.candidate_since is not None and (captured-self.candidate_since)*1000>=self.parameters['confirm_ms']-1e-7 and self.samples>=self.parameters['min_samples']:
            if candidate!=self.confirmed:
                self.confirmed = candidate
                self.state_id += 1
                if candidate=='open':
                    self.open_confirmed = True
            self.status = 'CONFIRMED'
        elif candidate is not None:
            self.status = 'CONFIRMING'
        return True

    def timeout(self):
        self.ready = False
        self.closed_since = None
        self.reset_filter()
        self.status,self.reason = 'TIMEOUT','夹持满 30 秒，须重新稳定张手再握拳'
        self.state_id += 1

    def snapshot(self, supported=True):
        elapsed = 0 if self.candidate_since is None or self.last_capture is None else max(0,self.last_capture-self.candidate_since)*1000
        progress = min(1.,elapsed/self.parameters['confirm_ms'],self.samples/self.parameters['min_samples'])
        return dict(source=self.source,enabled=self.enabled,supported=supported,
            status=self.status if supported or self.source=='B' else 'UNSUPPORTED',
            reason=self.reason if supported or self.source=='B' else 'CV 不支持：更新 robot 固件或手动切换 B',
            model_id=self.model_id,raw=deepcopy(self.raw),smoothed=deepcopy(self.smoothed),
            candidate=self.candidate,progress=progress,confirmed=self.confirmed,ready=self.ready,
            fresh=self.fresh(),parameters=deepcopy(self.parameters),sample_seq=self.last_seq,
            state_id=self.state_id,generation=self.generation)
